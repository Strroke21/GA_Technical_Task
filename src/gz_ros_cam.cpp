#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <gz/transport/Node.hh>

#include <gz/msgs/imu.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/camera_info.pb.h>

class MultiSensorBridge : public rclcpp::Node
{
public:
    MultiSensorBridge()
        : Node("multi_sensor_bridge")
    {
        auto qos_sensor =
            rclcpp::QoS(rclcpp::KeepLast(10))
                .best_effort()
                .durability_volatile();

        image_pub_ =
            create_publisher<sensor_msgs::msg::Image>(
                "/camera/image", 1);
        
        camera_info_pub_ =
            create_publisher<sensor_msgs::msg::CameraInfo>(
                "/camera/camera_info", 1);

        //--------------------------------------------------
        // Camera
        //--------------------------------------------------

        gz_node_.Subscribe("/world/anti_drone/model/ad_drone1/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image",
                           &MultiSensorBridge::ImageCallback,
                           this);

        gz_node_.Subscribe("/world/anti_drone/model/ad_drone1/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/camera_info",
                           &MultiSensorBridge::CameraInfoCallback,
                           this);

        RCLCPP_INFO(get_logger(),
                    "Multi Sensor Bridge Started");
    }

    //--------------------------------------------------
    // IMAGE/CAMERA callbacks
    // implement same way depending on your
    // Gazebo message type
    //--------------------------------------------------

    void ImageCallback(const gz::msgs::Image &msg) {        
        sensor_msgs::msg::Image ros;
        builtin_interfaces::msg::Time t;
        ros.header.frame_id = "camera";

        t.sec = msg.header().stamp().sec();
        t.nanosec = msg.header().stamp().nsec();
        ros.header.stamp = t;

        ros.height = msg.height();
        ros.width = msg.width();
        RCLCPP_INFO(get_logger(), "RGB: %d x %d", ros.width, ros.height);

        ros.encoding = "rgb8";

        ros.is_bigendian = false;

        ros.step = msg.step();

        ros.data.resize(msg.data().size());

        memcpy(
            ros.data.data(),
            msg.data().data(),
            msg.data().size());

        image_pub_->publish(ros);
    }

    void CameraInfoCallback(
        const gz::msgs::CameraInfo &msg) {
            sensor_msgs::msg::CameraInfo ros; 
        builtin_interfaces::msg::Time t;
        t.sec = msg.header().stamp().sec();
        t.nanosec = msg.header().stamp().nsec();
        ros.header.stamp = t;
        ros.header.frame_id = "zed2i_camera";
        ros.width = msg.width(); 
        ros.height = msg.height();
        double width = 1280.0;
        double height = 720.0;
        double hfov = 1.91986;

        double fx = width / (2.0 * std::tan(hfov / 2.0));
        double fy = fx;                  // assuming square pixels
        double cx = width / 2.0;
        double cy = height / 2.0;

        ros.k = {
          fx, 0, cx,
          0, fy, cy,
          0, 0, 1
          };

        ros.p = {
            fx, 0, cx, 0,
            0, fy, cy, 0,
            0, 0, 1, 0
        };

        ros.r = {
            1,0,0,
            0,1,0,
            0,0,1
        };

        camera_info_pub_->publish(ros);
        }

    //--------------------------------------------------

    gz::transport::Node gz_node_;

    
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr
        image_pub_;

    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr
        camera_info_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<MultiSensorBridge>());

    rclcpp::shutdown();
    return 0;
}