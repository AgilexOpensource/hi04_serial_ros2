#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <chrono>
#include <cerrno>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "installation_rotation.hpp"

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include "rclcpp/rclcpp.hpp"

#include <unistd.h>
#include <fcntl.h>
#include <asm/termbits.h>
#include <sys/ioctl.h>

#ifdef __cplusplus
extern "C"{
#endif
#include <poll.h>

#include "hipnuc_dec.h"

#define GRA_ACC          (9.8)
#define DEG_TO_RAD       (0.01745329)
#define UTESLA_TO_TESLA  (0.000001)
#define BUF_SIZE         (1024)
#ifdef __cplusplus
}
#endif



namespace hipnuc_driver
{
	using namespace std::chrono_literals;
	using namespace std;
	static hipnuc_raw_t raw;

	class IMUPublisher : public rclcpp::Node
	{
		public:
			
			IMUPublisher(const rclcpp::NodeOptions &options) : Node("IMU_publisher", options)	
			{
				this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
				this->declare_parameter<int>("baud_rate", 115200);
				this->declare_parameter<std::string>("frame_id", "base_link");
				this->declare_parameter<std::string>("imu_topic", "/IMU_data");
				this->declare_parameter<std::string>("euler_topic", "/euler_data");
				this->declare_parameter<std::string>("magnetic_topic", "/magnetic_data");
				this->declare_parameter<std::string>("temperature_topic", "/temperature_data");
				this->declare_parameter<std::string>("pressure_topic", "/pressure_data");
				this->declare_parameter<bool>("imu_switch", true);
				this->declare_parameter<bool>("euler_switch", false);
				this->declare_parameter<bool>("magnetic_switch", false);
				this->declare_parameter<bool>("temperature_switch", false);
				this->declare_parameter<bool>("pressure_switch", false);
				this->declare_parameter<bool>("publish_tf", false);
				this->declare_parameter<std::string>("tf_parent_frame", "world");
				this->declare_parameter<std::string>("tf_child_frame_id", "");

                wait_for_device_timeout = declare_parameter<double>("wait_for_device_timeout", -1.0);
                reconnect_timeout = declare_parameter<double>("reconnect_timeout", 6.0);
                reconnect_attempts = declare_parameter<int>("reconnect_attempts", -1);
                data_timeout = declare_parameter<double>("data_timeout", 2.0);
                const double install_roll = declare_parameter<double>("imu_install_roll_deg", 0.0);
                const double install_pitch = declare_parameter<double>("imu_install_pitch_deg", 0.0);
                const double install_yaw = declare_parameter<double>("imu_install_yaw_deg", 0.0);
                installation_rotation = InstallationRotation(install_roll, install_pitch, install_yaw);
                RCLCPP_INFO(get_logger(), "IMU right-hand attitude calibration RPY (degrees): [%g, %g, %g]",
                            install_roll, install_pitch, install_yaw);
                if (!std::isfinite(wait_for_device_timeout) ||
                    (wait_for_device_timeout < 0 && wait_for_device_timeout != -1.0) ||
                    !std::isfinite(reconnect_timeout) || reconnect_timeout <= 0 ||
                    !std::isfinite(data_timeout) || data_timeout <= 0 || reconnect_attempts < -1) {
                    throw std::invalid_argument("Invalid connection parameters: wait_for_device_timeout must be -1 or >= 0, reconnect_timeout/data_timeout > 0, reconnect_attempts >= -1");
                }

				this->get_parameter("serial_port", serial_port);
				this->get_parameter("baud_rate", baud_rate);
				this->get_parameter("frame_id", frame_id);
				this->get_parameter("imu_topic", imu_topic);
				this->get_parameter("euler_topic", euler_topic);
				this->get_parameter("magnetic_topic", magnetic_topic);
				this->get_parameter("temperature_topic", temperature_topic);
				this->get_parameter("pressure_topic", pressure_topic);
				this->get_parameter("imu_switch", imu_switch);
				this->get_parameter("euler_switch", euler_switch);
				this->get_parameter("magnetic_switch", magnetic_switch);
				this->get_parameter("temperature_switch", temperature_switch);
				this->get_parameter("pressure_switch", pressure_switch);
				this->get_parameter("publish_tf", publish_tf);
				this->get_parameter("tf_parent_frame", tf_parent_frame);
				this->get_parameter("tf_child_frame_id", tf_child_frame_id);
				if (tf_child_frame_id.empty()) {
					tf_child_frame_id = frame_id;
				}
				if (tf_child_frame_id.empty() || tf_child_frame_id.front() == '/' ||
					tf_child_frame_id.find_first_of(" \t\r\n\v\f") != std::string::npos) {
					throw std::invalid_argument("tf_child_frame_id must resolve to a nonempty frame name without a leading slash or whitespace");
				}
				if (publish_tf) {
					if (tf_parent_frame.empty() || tf_child_frame_id == tf_parent_frame ||
					    tf_parent_frame.front() == '/') {
						throw std::invalid_argument("TF frames must be nonempty, distinct, and have no leading slash");
					}
					tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
				}

				RCLCPP_INFO(this->get_logger(),"serial_port: %s\r\n", serial_port.c_str());
				RCLCPP_INFO(this->get_logger(), "baud_rate: %d\r\n", baud_rate);
				RCLCPP_INFO(this->get_logger(), "frame_id: %s\r\n", frame_id.c_str());
				RCLCPP_INFO(this->get_logger(), "imu_topic: %s\r\n", imu_topic.c_str());
				RCLCPP_INFO(this->get_logger(), "euler_topic: %s\r\n", euler_topic.c_str());
				RCLCPP_INFO(this->get_logger(), "magnetic_topic: %s\r\n", magnetic_topic.c_str());
				RCLCPP_INFO(this->get_logger(), "temperature_topic: %s\r\n", temperature_topic.c_str());
				RCLCPP_INFO(this->get_logger(), "pressure_topic: %s\r\n", pressure_topic.c_str());
				RCLCPP_INFO(this->get_logger(), "imu_switch: %d\r\n", imu_switch);
				RCLCPP_INFO(this->get_logger(), "euler_switch: %d\r\n", euler_switch);
				RCLCPP_INFO(this->get_logger(), "magnetic_switch: %d\r\n", magnetic_switch);
				RCLCPP_INFO(this->get_logger(), "temperature_switch: %d\r\n", temperature_switch);
				RCLCPP_INFO(this->get_logger(), "pressure_switch: %d\r\n", pressure_switch);
				RCLCPP_INFO(this->get_logger(), "publish_tf: %d\r\n", publish_tf);
				RCLCPP_INFO(this->get_logger(), "tf_parent_frame: %s\r\n", tf_parent_frame.c_str());
				RCLCPP_INFO(this->get_logger(), "tf_child_frame_id: %s\r\n", tf_child_frame_id.c_str());
                RCLCPP_INFO(this->get_logger(), "wait_for_device_timeout: %g", wait_for_device_timeout);
                RCLCPP_INFO(this->get_logger(), "reconnect_timeout: %g", reconnect_timeout);
                RCLCPP_INFO(this->get_logger(), "reconnect_attempts: %d", reconnect_attempts);
                RCLCPP_INFO(this->get_logger(), "data_timeout: %g", data_timeout);
				
				imu_pub = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS());
				euler_pub = this->create_publisher<geometry_msgs::msg::Vector3Stamped>(euler_topic, rclcpp::SensorDataQoS());
				magnetic_pub = this->create_publisher<sensor_msgs::msg::MagneticField>(magnetic_topic, rclcpp::SensorDataQoS());
				temp_pub = this->create_publisher<sensor_msgs::msg::Temperature>(temperature_topic, rclcpp::SensorDataQoS());
				pressure_pub = this->create_publisher<sensor_msgs::msg::FluidPressure>(pressure_topic, rclcpp::SensorDataQoS());
				
				running.store(true);
				reader_thread = std::thread([this]() {this->read_loop(); });
			}

			~IMUPublisher() override
			{
				running.store(false);

				if (reader_thread.joinable())
					reader_thread.join();
				
				if (fd >= 0) {
					close(fd);
					fd = -1;
				}
			}

		private: 
            using SteadyClock = std::chrono::steady_clock;

            bool active() const { return rclcpp::ok() && running.load(); }

            void fail(const char *reason)
            {
                RCLCPP_ERROR(get_logger(), "%s: %s; exiting node", serial_port.c_str(), reason);
                failed.store(true);
                running.store(false);
                rclcpp::shutdown();
            }

            void disconnect(const std::string &reason)
            {
                RCLCPP_ERROR(get_logger(), "Serial device %s disconnected: %s",
                             serial_port.c_str(), reason.c_str());
                if (fd >= 0) close(fd);
                fd = -1;
            }

            void read_loop()
            {
                const auto startup = SteadyClock::now();
                auto next_attempt = startup;
                auto last_frame = startup;
                bool ever_connected = false;
                bool confirmed = false;
                int attempts = 0;
                while (active()) {
                    const auto now = SteadyClock::now();
                    if (!ever_connected && wait_for_device_timeout >= 0 &&
                        std::chrono::duration<double>(now - startup).count() >= wait_for_device_timeout) {
                        fail("wait_for_device_timeout expired before receiving valid IMU data");
                        break;
                    }
                    if (fd < 0) {
                        if (ever_connected && reconnect_attempts >= 0 && attempts >= reconnect_attempts) {
                            fail("reconnect_attempts exhausted");
                            break;
                        }
                        if (now < next_attempt) {
                            std::this_thread::sleep_for(20ms);
                            continue;
                        }
                        if (ever_connected) {
                            if (reconnect_attempts >= 0) ++attempts;
                            RCLCPP_INFO(get_logger(), "Reconnecting to configured serial port %s (attempt %d, limit %d)",
                                        serial_port.c_str(), attempts, reconnect_attempts);
                        }
                        fd = open_ttyport(serial_port, baud_rate);
                        next_attempt = SteadyClock::now() +
                            std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(reconnect_timeout));
                        if (fd < 0) continue;
                        raw = {};
                        imu_msg = decltype(imu_msg)();
                        magnetic_msg = decltype(magnetic_msg)();
                        euler_msg = decltype(euler_msg)();
                        temp_msg = decltype(temp_msg)();
                        pre_msg = decltype(pre_msg)();
                        confirmed = false;
                        last_frame = SteadyClock::now();
                    }

                    if (std::chrono::duration<double>(SteadyClock::now() - last_frame).count() >= data_timeout) {
                        disconnect("no valid IMU data within data_timeout");
                        next_attempt = SteadyClock::now() +
                            std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(reconnect_timeout));
                        continue;
                    }
                    struct pollfd p{};
                    p.fd = fd;
                    p.events = POLLIN;
                    int rpoll = poll(&p, 1, 20);
                    std::string error;
                    if (rpoll < 0 && errno != EINTR) error = std::strerror(errno);
                    if (rpoll > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL)))
                        error = "poll reported hangup/error (device unplugged)";
                    if (!error.empty()) {
                        disconnect(error);
                        next_attempt = SteadyClock::now() +
                            std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(reconnect_timeout));
                        continue;
                    }
                    if (rpoll <= 0 || !(p.revents & POLLIN)) continue;
                    int n = read(fd, buf, sizeof(buf));
                    if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
                    if (n <= 0) {
                        disconnect(n == 0 ? "end of serial stream" : std::strerror(errno));
                        next_attempt = SteadyClock::now() +
                            std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(reconnect_timeout));
                        continue;
                    }

					for (int i = 0; i < n; i++) {
						int rev = hipnuc_input(&raw, buf[i]);
						if (!rev) continue;

                        if (raw.hi83.tag == 0x83)
                        {
                            uint32_t bm = raw.hi83.data_bitmap;

                            if (bm & HI83_BMAP_QUAT)
                            {
                                imu_msg.orientation.w = raw.hi83.quat[0];
                                imu_msg.orientation.x = raw.hi83.quat[1];
                                imu_msg.orientation.y = raw.hi83.quat[2];
                                imu_msg.orientation.z = raw.hi83.quat[3];
                            }
                            if (bm & HI83_BMAP_GYR_B)
                            {
                                imu_msg.angular_velocity.x = raw.hi83.gyr_b[0];
                                imu_msg.angular_velocity.y = raw.hi83.gyr_b[1];
                                imu_msg.angular_velocity.z = raw.hi83.gyr_b[2];
                            }
                            if (bm & HI83_BMAP_ACC_B)
                            {
                                imu_msg.linear_acceleration.x = raw.hi83.acc_b[0];
                                imu_msg.linear_acceleration.y = raw.hi83.acc_b[1];
                                imu_msg.linear_acceleration.z = raw.hi83.acc_b[2];
                            }
							if (bm & HI83_BMAP_MAG_B)
							{
								magnetic_msg.magnetic_field.x = raw.hi83.mag_b[0] * UTESLA_TO_TESLA ;
								magnetic_msg.magnetic_field.y = raw.hi83.mag_b[1] * UTESLA_TO_TESLA ;
								magnetic_msg.magnetic_field.z = raw.hi83.mag_b[2] * UTESLA_TO_TESLA ;
							}

							if (bm & HI83_BMAP_RPY)
							{
								euler_msg.vector.x = raw.hi83.rpy[0] * DEG_TO_RAD;
								euler_msg.vector.y = raw.hi83.rpy[1] * DEG_TO_RAD;
								euler_msg.vector.z = raw.hi83.rpy[2] * DEG_TO_RAD;
							}

							if (bm & HI83_BMAP_AIR_PRESSURE)
							{
								pre_msg.fluid_pressure = raw.hi83.air_pressure;
							}

							if (bm & HI83_BMAP_TEMPERATURE)
							{
								temp_msg.temperature = raw.hi83.temperature;
							}

							if (!(raw.hi83.main_status & (1 << 11)) && (bm & HI83_BMAP_UTC))
							{
								imu_msg.header.stamp.sec = utc_to_unix(2000 + raw.hi83.utc.year, raw.hi83.utc.month, raw.hi83.utc.day, raw.hi83.utc.hour, raw.hi83.utc.min, raw.hi83.utc.sec_ms / 1000 % 60);
								imu_msg.header.stamp.nanosec = raw.hi83.utc.sec_ms % 1000 * 1000000;

								magnetic_msg.header.stamp.sec = utc_to_unix(2000 + raw.hi83.utc.year, raw.hi83.utc.month, raw.hi83.utc.day, raw.hi83.utc.hour, raw.hi83.utc.min, raw.hi83.utc.sec_ms / 1000 % 60);
								magnetic_msg.header.stamp.nanosec = raw.hi83.utc.sec_ms % 1000 * 1000000;

								euler_msg.header.stamp.sec = utc_to_unix(2000 + raw.hi83.utc.year, raw.hi83.utc.month, raw.hi83.utc.day, raw.hi83.utc.hour, raw.hi83.utc.min, raw.hi83.utc.sec_ms / 1000 % 60);
								euler_msg.header.stamp.nanosec = raw.hi83.utc.sec_ms % 1000 * 1000000;

								temp_msg.header.stamp.sec = utc_to_unix(2000 + raw.hi83.utc.year, raw.hi83.utc.month, raw.hi83.utc.day, raw.hi83.utc.hour, raw.hi83.utc.min, raw.hi83.utc.sec_ms / 1000 % 60);
								temp_msg.header.stamp.nanosec = raw.hi83.utc.sec_ms % 1000 * 1000000;

								pre_msg.header.stamp.sec = utc_to_unix(2000 + raw.hi83.utc.year, raw.hi83.utc.month, raw.hi83.utc.day, raw.hi83.utc.hour, raw.hi83.utc.min, raw.hi83.utc.sec_ms / 1000 % 60);
								pre_msg.header.stamp.nanosec = raw.hi83.utc.sec_ms % 1000 * 1000000;

							}
							else
							{
								imu_msg.header.stamp = rclcpp::Clock().now();
								magnetic_msg.header.stamp = rclcpp::Clock().now();
								euler_msg.header.stamp = rclcpp::Clock().now();
								temp_msg.header.stamp = rclcpp::Clock().now();
								pre_msg.header.stamp = rclcpp::Clock().now();
							}
                        }
                        else if (raw.hi91.tag == 0x91)
                        {
                            imu_msg.orientation.w = raw.hi91.quat[0];
                            imu_msg.orientation.x = raw.hi91.quat[1]; 
                            imu_msg.orientation.y = raw.hi91.quat[2];
                            imu_msg.orientation.z = raw.hi91.quat[3];
                            imu_msg.angular_velocity.x = raw.hi91.gyr[0] * DEG_TO_RAD;
                            imu_msg.angular_velocity.y = raw.hi91.gyr[1] * DEG_TO_RAD;
                            imu_msg.angular_velocity.z = raw.hi91.gyr[2] * DEG_TO_RAD;
                            imu_msg.linear_acceleration.x = raw.hi91.acc[0] * GRA_ACC;
                            imu_msg.linear_acceleration.y = raw.hi91.acc[1] * GRA_ACC;
                            imu_msg.linear_acceleration.z = raw.hi91.acc[2] * GRA_ACC;

							euler_msg.vector.x = raw.hi91.roll  * DEG_TO_RAD;
							euler_msg.vector.y = raw.hi91.pitch * DEG_TO_RAD;
							euler_msg.vector.z = raw.hi91.yaw   * DEG_TO_RAD;

							magnetic_msg.magnetic_field.x = raw.hi91.mag[0] * UTESLA_TO_TESLA ;
							magnetic_msg.magnetic_field.y = raw.hi91.mag[1] * UTESLA_TO_TESLA ;
							magnetic_msg.magnetic_field.z = raw.hi91.mag[2] * UTESLA_TO_TESLA ;

							temp_msg.temperature = raw.hi91.temp;

							pre_msg.fluid_pressure = raw.hi91.air_pressure;

							imu_msg.header.stamp = rclcpp::Clock().now();
							magnetic_msg.header.stamp = rclcpp::Clock().now();
							euler_msg.header.stamp = rclcpp::Clock().now();
							temp_msg.header.stamp = rclcpp::Clock().now();
							pre_msg.header.stamp = rclcpp::Clock().now();
                        }
						else 
							continue;

                        last_frame = SteadyClock::now();
                        if (!confirmed) {
                            RCLCPP_INFO(get_logger(), "Connected to %s: valid IMU data received; retry count reset",
                                        serial_port.c_str());
                            confirmed = true;
                            ever_connected = true;
                            attempts = 0;
                        }

                        // Keep the cached decoder messages in sensor coordinates. HI83 may
                        // omit fields; rotating that cache would apply calibration repeatedly.
                        auto imu_msg = this->imu_msg;
                        auto magnetic_msg = this->magnetic_msg;
                        auto euler_msg = this->euler_msg;
                        installation_rotation.apply(imu_msg, magnetic_msg, euler_msg);

                        if (tf_broadcaster) {
                            geometry_msgs::msg::TransformStamped transform;
                            transform.header.stamp = imu_msg.header.stamp;
                            transform.header.frame_id = tf_parent_frame;
                            transform.child_frame_id = tf_child_frame_id;
                            // IMU provides orientation only; translation remains zero.
                            auto q = imu_msg.orientation;
                            const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
                            if (std::isfinite(norm) && norm > 1e-6) {
                                q.x /= norm;
                                q.y /= norm;
                                q.z /= norm;
                                q.w /= norm;
                                transform.transform.rotation = q;
                                tf_broadcaster->sendTransform(transform);
                            } else {
                                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                                     "Skipping TF: invalid IMU quaternion");
                            }
                        }

						if (imu_switch) {
							imu_msg.header.frame_id = frame_id;
							imu_pub->publish(imu_msg);
						}
                       
						if (magnetic_switch) {
							magnetic_msg.header.frame_id = frame_id;
							magnetic_pub->publish(magnetic_msg);
						}
						
						if (euler_switch) {
							euler_msg.header.frame_id = frame_id;
							euler_pub->publish(euler_msg);
						}

						if (temperature_switch) {
							temp_msg.header.frame_id = frame_id;
							temp_pub->publish(temp_msg);
						}

						if (pressure_switch) {
							pre_msg.header.frame_id = frame_id;
							pressure_pub->publish(pre_msg);
						}	
					}
				}
			}

			int open_ttyport(const std::string &tty_port, int baud)
			{
				const char *port_device = tty_port.c_str();
				int serial_port = open(port_device, O_RDWR | O_NOCTTY | O_NONBLOCK);
				if (serial_port < 0)
				{
					RCLCPP_ERROR(this->get_logger(), "Error opening serial port %s: %s", port_device, std::strerror(errno));
					return -1;
				}

				struct termios2 tty {};

				if (ioctl(serial_port, TCGETS2, &tty) != 0)
				{
					RCLCPP_ERROR(this->get_logger(), "TCGETS2 failed: %s ", std::strerror(errno));
					close(serial_port);
					return -1;
				}

				tty.c_cflag &= ~CBAUD;
				tty.c_cflag |= BOTHER;

				tty.c_ispeed = baud;
				tty.c_ospeed = baud;

				tty.c_cflag |= CS8;
				tty.c_cflag &= ~PARENB;
				tty.c_cflag &= ~CSTOPB;
				tty.c_cflag &= ~CRTSCTS;

				tty.c_lflag &= ~ICANON;
				tty.c_lflag &= ~ECHO;
				tty.c_lflag &= ~ECHOE;
				tty.c_lflag &= ~ECHONL;
				tty.c_lflag &= ~ISIG;

				tty.c_iflag &= ~(IXON | IXOFF | IXANY);
				tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

				tty.c_cc[VTIME] = 10;
				tty.c_cc[VMIN] = 0;

				if (ioctl(serial_port, TCSETS2, &tty) != 0)
				{
					RCLCPP_ERROR(this->get_logger(), "TCSETS2 failed : %s", std::strerror(errno));
					close(serial_port);
					return -1;
				}

				return serial_port;
			}

			time_t utc_to_unix(int year, int month, int day, int hour, int minute, int second) 
			{
				struct tm tm_time;
				time_t timestamp;

				tm_time.tm_year = year - 1900;
				tm_time.tm_mon = month - 1;
				tm_time.tm_mday = day;
				tm_time.tm_hour = hour;
				tm_time.tm_min = minute;
				tm_time.tm_sec = second;
				tm_time.tm_isdst = 0;  
				

				#ifdef _WIN32
				timestamp = _mkgmtime(&tm_time);  
				#else
				timestamp = timegm(&tm_time);
				#endif
				
				return timestamp;
			}

			int fd = -1;
            InstallationRotation installation_rotation;
            double wait_for_device_timeout;
            double reconnect_timeout;
            double data_timeout;
            int reconnect_attempts;
            std::atomic<bool> failed{false};
        public:
            bool has_failed() const { return failed.load(); }
        private:
			uint8_t buf[BUF_SIZE] = {0};

			std::string serial_port;
			int baud_rate;
			std::string frame_id;
			bool imu_switch;
			bool euler_switch;
			bool magnetic_switch;
			bool temperature_switch;
			bool pressure_switch;
			std::string imu_topic;
			std::string euler_topic;
			std::string magnetic_topic;
			std::string temperature_topic;
			std::string pressure_topic;
			bool publish_tf;
			std::string tf_parent_frame;
			std::string tf_child_frame_id;
			std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

			sensor_msgs::msg::Imu imu_msg;
			sensor_msgs::msg::MagneticField magnetic_msg;
			geometry_msgs::msg::Vector3Stamped euler_msg;
			sensor_msgs::msg::Temperature temp_msg;
			sensor_msgs::msg::FluidPressure pre_msg;

			rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
			rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr magnetic_pub;
			rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr euler_pub;
			rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temp_pub;
			rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr pressure_pub;
			
			std::atomic<bool> running{false};
			std::thread reader_thread;
	};
}


int main(int argc, const char * argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::NodeOptions options;
	options.use_intra_process_comms(true);
	auto node = std::make_shared<hipnuc_driver::IMUPublisher>(options);
    rclcpp::spin(node);
    const bool failed = node->has_failed();
    if (rclcpp::ok()) rclcpp::shutdown();
    return failed ? 1 : 0;
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(hipnuc_driver::IMUPublisher)
