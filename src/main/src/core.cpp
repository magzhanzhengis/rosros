#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <websocketpp/config/asio_no_tls.hpp>
#include <websocketpp/client.hpp>
#include <json/json.h>
#include <boost/archive/iterators/base64_from_binary.hpp>
#include <boost/archive/iterators/transform_width.hpp>

#define CAMERA_TOPIC "/csi_cam_0/image_raw"
#define IMU_TOPIC "/imu/data"
#define WEBSOCKET_ADDR "ws://34.88.182.215:9090/"

class Core
{
private:
    ros::NodeHandle nh;
    ros::Subscriber imu_sub;
    ros::Subscriber camera_sub;

    typedef websocketpp::client<websocketpp::config::asio> client;
    client ws;
    websocketpp::connection_hdl hdl;

public:
    Core()
    {
        ws.init_asio();

        ws.set_open_handler(bind(&Core::on_open,this,::_1));
        ws.set_close_handler(bind(&Core::on_close,this,::_1));
        ws.set_message_handler(bind(&Core::on_message,this,::_1,::_2));
        ws.set_fail_handler(bind(&Core::on_fail,this,::_1));

        websocketpp::lib::error_code ec;
        client::connection_ptr con = ws.get_connection(WEBSOCKET_ADDR, ec);
        if (ec) {
            std::cout << "Error during connection initialization: " << ec.message() << std::endl;
            return;
        }
        hdl = con->get_handle();
        ws.connect(con);

        imu_sub = nh.subscribe(IMU_TOPIC, 1, &Core::imu_callback, this);
        camera_sub = nh.subscribe(CAMERA_TOPIC, 1, &Core::camera_callback, this);

        ws.run();
    }

    void on_open(websocketpp::connection_hdl hdl) 
    {
        // handle opening of the WebSocket connection
    }

    void on_close(websocketpp::connection_hdl hdl) 
    {
        // handle closing of the WebSocket connection
    }

    void on_fail(websocketpp::connection_hdl hdl) 
    {
        std::cout << "Connection to server failed!" << std::endl;
        // handle connection failure
    }

    void on_message(websocketpp::connection_hdl hdl, client::message_ptr msg) 
    {
        // handle incoming messages
    }

    void imu_callback(const sensor_msgs::Imu::ConstPtr& msg) 
    {
        // process IMU data
    }

    void camera_callback(const sensor_msgs::ImageConstPtr& msg) 
    {
        // convert ROS Image to OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return;
        }

        // convert OpenCV Mat to JPEG
        std::vector<uchar> buffer;
        cv::imencode(".jpg", cv_ptr->image, buffer);

        // encode JPEG to Base64
        std::string base64 = base64_encode(buffer.data(), buffer.size());

        // send over WebSocket
        if (ws.is_open(hdl)) {
            ws.send(hdl, base64, websocketpp::frame::opcode::text);
        } else {
            std::cout << "Failed to send message as WebSocket connection is closed" << std::endl;
        }
    }

    std::string base64_encode(unsigned char const* bytes_to_encode, size_t len) {
        namespace bai = boost::archive::iterators;

        std::stringstream os;
        typedef bai::base64_from_binary<bai::transform_width<const char *, 6, 8> > base64_enc; // compose all the above operations in to a new iterator
        std::copy(base64_enc(bytes_to_encode), base64_enc(bytes_to_encode + len), std::ostream_iterator<char>(os));

        return os.str();
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "core");
    Core core_instance;

    return 0;
}
