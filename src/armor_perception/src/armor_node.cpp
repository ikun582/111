#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

using namespace std::chrono_literals;

struct ArmorBox 
{      cv::Point2f p[4];
       cv::Point2f p640[4];
       float conf;
};

bool cmpByConf(ArmorBox a, ArmorBox b) {
    return a.conf > b.conf;  
}

static void putLabel(cv::Mat& img,const std::string& txt, cv::Point org) {
    int baseline = 0;
    cv::Size sz = cv::getTextSize(txt, cv::FONT_HERSHEY_SIMPLEX, 0.52, 1, &baseline);
    cv::rectangle(img, cv::Rect(org.x, org.y - sz.height, sz.width, sz.height + baseline),
              cv::Scalar(0, 0, 0), cv::FILLED);
    cv::putText(img, txt, org, cv::FONT_HERSHEY_SIMPLEX, 0.52,
            cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
}

static geometry_msgs::msg::Quaternion cvRotToQuat(const cv::Mat& R) {
    tf2::Matrix3x3 m(R.at<double>(0,0), R.at<double>(0,1), R.at<double>(0,2),
                     R.at<double>(1,0), R.at<double>(1,1), R.at<double>(1,2),
                     R.at<double>(2,0), R.at<double>(2,1), R.at<double>(2,2));
    tf2::Quaternion q;
    m.getRotation(q);
    geometry_msgs::msg::Quaternion out;
    out.x = q.x(); out.y = q.y(); out.z = q.z(); out.w = q.w();
    return out;
}

struct Detection {
    std::vector<ArmorBox> boxes;
    float scale;
    int pad_x,pad_y;
};


class ArmorNode : public rclcpp::Node {
public:
    ArmorNode() : Node("armor_node") {
    model_path_ = declare_parameter<std::string>("model_path", "0526.onnx");
    video_path_ = declare_parameter<std::string>("video_path", "original_video.mp4");
    conf_thres_ = declare_parameter<double>("conf_thres", 0.3);
    min_dist_ = declare_parameter<double>("min_dist",36.0);
    alpha_ = declare_parameter<double>("filter.alpha", 0.3);  // EMA 系数，越小越平滑
    fx_       = declare_parameter<double>("camera.fx", 3571.189);
    fy_       = declare_parameter<double>("camera.fy", 3569.023);
    cx_       = declare_parameter<double>("camera.cx", 683.6);
    cy_       = declare_parameter<double>("camera.cy", 565.58);
    armor_w_  = declare_parameter<double>("armor.width", 0.135);
    armor_h_  = declare_parameter<double>("armor.height", 0.055);
    auto d = declare_parameter<std::vector<double>>("camera.dist", {-0.0298, 0.3715, 0.0012, -0.0026, 0.0});
    dist_ = (cv::Mat_<double>(1, 5) << d[0], d[1], d[2], d[3], d[4]);
    auto t = declare_parameter<std::vector<double>>("extrinsics.t_cam2base", {0.0462, 0.0, -0.0604});
    auto r = declare_parameter<std::vector<double>>("extrinsics.r_cam2base", {0.0, 0.091, 0.0});
    t_cam2base_ = (cv::Mat_<double>(3,1) << t[0], t[1], t[2]);
    cv::Mat rv = (cv::Mat_<double>(3,1) << r[0], r[1], r[2]);
    cv::Rodrigues(rv, R_cam2base_);
   
static_tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
geometry_msgs::msg::TransformStamped tf;
tf.header.stamp = now();
tf.header.frame_id="base_link";
tf.child_frame_id  = "camera_link";
tf.transform.translation.x = t[0];   
tf.transform.translation.y = t[1];  
tf.transform.translation.z = t[2];  
tf.transform.rotation = cvRotToQuat(R_cam2base_);
static_tf_->sendTransform(tf);

tf.header.frame_id = "camera_link";     
tf.child_frame_id  = "camera_optical_frame";
tf.transform.translation.x = 0.0;        
tf.transform.translation.y = 0.0;
tf.transform.translation.z = 0.0;
tf2::Quaternion q;
q.setRPY(-CV_PI / 2, 0.0, -CV_PI / 2);
tf.transform.rotation.x = q.x();
tf.transform.rotation.y = q.y();
tf.transform.rotation.z = q.z();
tf.transform.rotation.w = q.w();
static_tf_->sendTransform(tf);  

    pub_=create_publisher<std_msgs::msg::Float32>("/armor/conf",10);
    image_pub_=create_publisher<sensor_msgs::msg::CompressedImage>("/armor/image", 10);
    tf_buffer_=std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    point_pub_=create_publisher<geometry_msgs::msg::PointStamped>("/armor/target", 10);
    net_ = cv::dnn::readNetFromONNX(model_path_);
    cap_.open(video_path_);
    timer_= create_wall_timer(30ms,[this](){ tick();});
    }
private:
    void tick() {
       conf_thres_ = get_parameter("conf_thres").as_double();
       cv::Mat frame;
       if(!cap_.read(frame)) {              // 这一帧没读到（多半是视频播完了）
           cap_.set(cv::CAP_PROP_POS_FRAMES, 0);  // 把播放位置拉回第 0 帧
           if(!cap_.read(frame)) return;          // 从头再读一次；还读不到才退出
       }
       
       Detection det = detect(frame);

       cv::Mat K640 = (cv::Mat_<double>(3,3) <<
    fx_ * det.scale, 0.0, cx_ * det.scale + det.pad_x,
    0.0, fy_ * det.scale, cy_ * det.scale + det.pad_y,
    0.0, 0.0, 1.0);

for (int n = 0; n < (int)det.boxes.size(); n++) {
        ArmorBox b = det.boxes[n];
        double w = armor_w_, h = armor_h_;

        std::vector<cv::Point3f> pts3d = {
            cv::Point3f(float(-w/2), float(-h/2), 0),
            cv::Point3f(float(-w/2), float( h/2), 0),
            cv::Point3f(float( w/2), float( h/2), 0),
            cv::Point3f(float( w/2), float(-h/2), 0)
        };
        std::vector<cv::Point2f> pts2d(b.p640, b.p640 + 4);

        cv::Mat rvec, tvec;
        bool ok = cv::solvePnP(pts3d, pts2d, K640, dist_, rvec, tvec,
                               false, cv::SOLVEPNP_IPPE);
        if (ok) {
            double d = cv::norm(tvec);
            std::string txt = cv::format("D:%.2fm", d);
            putLabel(frame, txt, cv::Point(cvRound(b.p[0].x), cvRound(b.p[0].y) - 12));

            // 第六级：重投影验证
            std::vector<cv::Point2f> reproj;
            cv::projectPoints(pts3d, rvec, tvec, K640, dist_, reproj);
            float inv_s = 1.0f / det.scale;
            for (int k = 0; k < 4; k++) {
                cv::Point2f q((reproj[k].x - det.pad_x) * inv_s,
                              (reproj[k].y - det.pad_y) * inv_s);
                cv::circle(frame, q, 8, cv::Scalar(0, 0, 255), 2);
            }
            double sum = 0.0;
            for (int k = 0; k < 4; k++) {
                double dx = reproj[k].x - pts2d[k].x;
                double dy = reproj[k].y - pts2d[k].y;
                sum += dx * dx + dy * dy;
            }
            double rms = std::sqrt(sum / 4.0);
            std::string rtxt = cv::format("RMS:%.2fpx", rms);
            putLabel(frame, rtxt, cv::Point(cvRound(b.p[0].x), cvRound(b.p[0].y) + 18));

            // EMA 滤波：第一帧直接用测量值，之后按 alpha 混合历史
            if (!filt_init_) { filt_tvec_ = tvec.clone(); filt_init_ = true; }
            else             { filt_tvec_ = alpha_ * tvec + (1.0 - alpha_) * filt_tvec_; }

            // 图上同时打原始距离和滤波后距离，对比抖动
            putLabel(frame, cv::format("RAW:%.2fm", cv::norm(tvec)),
                      cv::Point(cvRound(b.p[0].x), cvRound(b.p[0].y) + 36));
            putLabel(frame, cv::format("EMA:%.2fm", cv::norm(filt_tvec_)),
                      cv::Point(cvRound(b.p[0].x), cvRound(b.p[0].y) + 54));

        geometry_msgs::msg::PointStamped pt;
        pt.header.stamp = now();
        pt.header.frame_id = "camera_optical_frame";
        pt.point.x = filt_tvec_.at<double>(0);   // 发布滤波后的位置
        pt.point.y = filt_tvec_.at<double>(1);
        pt.point.z = filt_tvec_.at<double>(2);

        try {
            auto tf = tf_buffer_->lookupTransform("base_link", "camera_optical_frame",
                                      tf2::TimePointZero);
            tf2::doTransform(pt, pt, tf);
            pt.header.frame_id = "base_link";
                point_pub_->publish(pt);
}  catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "TF 查询失败: %s", ex.what());
}

        }

        for(int i=0;i<4;i++){
            cv::circle(frame,b.p[i],5,cv::Scalar(0,255,0),-1);
            cv::line(frame,b.p[i],b.p[(i+1)%4],cv::Scalar(0,255,0),2);
        }
    }
    sensor_msgs::msg::CompressedImage msg;
    msg.format ="jpeg";
    std::vector<uchar> buf;
    cv::imencode(".jpg",frame,buf);
    msg.data = buf;
    image_pub_->publish(msg);
     }

std::vector<ArmorBox> dedup(std::vector<ArmorBox> boxes) {
    std::sort(boxes.begin(), boxes.end(), cmpByConf);
    std::vector<ArmorBox> keep;
    std::vector<cv::Point2f> centers;    
    for (int n = 0; n < (int)boxes.size(); n++) {
        ArmorBox b = boxes[n];          
        cv::Point2f c(0, 0);
        for (int k = 0; k < 4; k++) c += b.p[k];
        c *= 0.25f;                   
        bool dup = false;
        for (int i = 0; i < (int)keep.size(); i++) {
            if (cv::norm(c - centers[i]) < min_dist_) { 
                dup = true; break;
            }
        }
        if (!dup) { keep.push_back(b); centers.push_back(c); }
    }
    return keep;
}

Detection detect(const cv::Mat& frame) {
    Detection det;
    det.scale = std::min(640.f / frame.cols, 640.f / frame.rows);
    int nw = cvRound(frame.cols * det.scale);
    int nh = cvRound(frame.rows * det.scale);
    det.pad_x = (640 - nw) / 2;
    det.pad_y = (640 - nh) / 2;

    cv::Mat lb = cv::Mat::zeros(640, 640, CV_8UC3), rs;
    cv::resize(frame, rs, cv::Size(nw, nh));
    rs.copyTo(lb(cv::Rect(det.pad_x, det.pad_y, nw, nh)));

    cv::Mat blob = cv::dnn::blobFromImage(lb, 1.0 / 255.0, cv::Size(640, 640), cv::Scalar(), true, false);
    net_.setInput(blob);
    cv::Mat out = net_.forward();

    float inv_s = 1.0f / det.scale;
    for (int i = 0; i < out.size[1]; i++) {
        const float* row = out.ptr<float>(0, i);
        float conf = 1.f / (1.f + std::exp(-row[8]));
        if (conf < conf_thres_) continue;

        ArmorBox b;
        b.conf = conf;
        for (int k = 0; k < 4; k++) {
            float u = row[2*k], v = row[2*k+1];
            b.p640[k] = cv::Point2f(u, v);
            b.p[k]    = cv::Point2f((u - det.pad_x) * inv_s,
                                    (v - det.pad_y) * inv_s);
        }
        det.boxes.push_back(b);
    }
    det.boxes = dedup(det.boxes);
    return det;
}



    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr image_pub_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr point_pub_;
    cv::dnn::Net net_;
    cv::VideoCapture cap_;
    std::string model_path_, video_path_;
    double conf_thres_;
    double min_dist_;
    double fx_, fy_, cx_, cy_;
    double armor_w_, armor_h_;
    cv::Mat dist_, t_cam2base_, R_cam2base_;
    // EMA 滤波：跨帧保存上一帧位置和系数
    cv::Mat filt_tvec_;
    bool filt_init_ = false;
    double alpha_;
};

int main(int argc,char** argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<ArmorNode>());
    rclcpp::shutdown();
    return 0;

}
