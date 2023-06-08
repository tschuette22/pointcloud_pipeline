#include "rclcpp/rclcpp.hpp"
#include <tf2/transform_datatypes.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
// #include <geometry_msgs/TransformStamped.h>
#include <rclcpp/qos.hpp>
#include "boost/lexical_cast.hpp"
// PCL specific includes
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <tf2/convert.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <Eigen/Geometry> // for Quaternionf


std::ostream& operator<< (std::ostream& os, const geometry_msgs::msg::TransformStamped& t)
{  
    os << t.transform.translation.x;
    os << ',' << t.transform.translation.y;
    os << ',' << t.transform.translation.z;
    os << ',' << t.transform.rotation.x;
    os << ',' << t.transform.rotation.y;
    os << ',' << t.transform.rotation.z;
    os << ',' << t.transform.rotation.w;
    return os;
};


class PerceptionNode : public rclcpp::Node
{
    public:
        PerceptionNode()
        : Node("perception_node", rclcpp::NodeOptions()
                                          .allow_undeclared_parameters(true)
                                          .automatically_declare_parameters_from_overrides(true))
        {
            /*
             * SET UP PUBLISHERS
             */
            RCLCPP_INFO(this->get_logger(), "Setting up publishers");

            filtered_cloud_publisher_ =
                this->create_publisher<sensor_msgs::msg::PointCloud2>("filtered_cloud", 1);


            /*
             * SET UP PARAMETERS (COULD BE INPUT FROM LAUNCH FILE/TERMINAL)
             */
            rclcpp::Parameter cloud_topic_param, world_frame_param, map_frame_param, lidar_frame_param, pcl_data_path_param, voxel_leaf_size_param,
                x_filter_min_param, x_filter_max_param, y_filter_min_param, y_filter_max_param, z_filter_min_param,
                z_filter_max_param, x_inv_filter_min_param, x_inv_filter_max_param, y_inv_filter_min_param, y_inv_filter_max_param, z_inv_filter_min_param,
                z_inv_filter_max_param, plane_max_iter_param, plane_dist_thresh_param, cluster_tol_param,
                cluster_min_size_param, cluster_max_size_param;

            RCLCPP_INFO(this->get_logger(), "Getting parameters");

            this->get_parameter_or("cloud_topic", cloud_topic_param, rclcpp::Parameter("", "/kinect/depth_registered/points"));
            this->get_parameter_or("world_frame", world_frame_param, rclcpp::Parameter("", "utm"));
            this->get_parameter_or("map_frame", map_frame_param, rclcpp::Parameter("", "map"));
            this->get_parameter_or("lidar_frame", lidar_frame_param, rclcpp::Parameter("", "kinect_link"));
            this->get_parameter_or("pcl_data_path", pcl_data_path_param, rclcpp::Parameter("", "/home/karuna/Data/pcd/"));
            this->get_parameter_or("voxel_leaf_size", voxel_leaf_size_param, rclcpp::Parameter("", 0.002));
            this->get_parameter_or("x_filter_min", x_filter_min_param, rclcpp::Parameter("", -2.5));
            this->get_parameter_or("x_filter_max", x_filter_max_param, rclcpp::Parameter("", 2.5));
            this->get_parameter_or("y_filter_min", y_filter_min_param, rclcpp::Parameter("", -2.5));
            this->get_parameter_or("y_filter_max", y_filter_max_param, rclcpp::Parameter("", 2.5));
            this->get_parameter_or("z_filter_min", z_filter_min_param, rclcpp::Parameter("", -2.5));
            this->get_parameter_or("z_filter_max", z_filter_max_param, rclcpp::Parameter("", 2.5));
            this->get_parameter_or("x_inv_filter_min", x_inv_filter_min_param, rclcpp::Parameter("", -2.5));
            this->get_parameter_or("x_inv_filter_max", x_inv_filter_max_param, rclcpp::Parameter("", 2.5));
            this->get_parameter_or("y_inv_filter_min", y_inv_filter_min_param, rclcpp::Parameter("", -2.5));
            this->get_parameter_or("y_inv_filter_max", y_inv_filter_max_param, rclcpp::Parameter("", 2.5));
            this->get_parameter_or("z_inv_filter_min", z_inv_filter_min_param, rclcpp::Parameter("", -2.5));
            this->get_parameter_or("z_inv_filter_max", z_inv_filter_max_param, rclcpp::Parameter("", 2.5));
            this->get_parameter_or("plane_max_iterations", plane_max_iter_param, rclcpp::Parameter("", 50));
            this->get_parameter_or("plane_distance_threshold", plane_dist_thresh_param, rclcpp::Parameter("", 0.05));
            this->get_parameter_or("cluster_tolerance", cluster_tol_param, rclcpp::Parameter("", 0.01));
            this->get_parameter_or("cluster_min_size", cluster_min_size_param, rclcpp::Parameter("", 1));
            this->get_parameter_or("cluster_max_size", cluster_max_size_param, rclcpp::Parameter("", 10000));

            cloud_topic = cloud_topic_param.as_string();
            world_frame = world_frame_param.as_string();
            map_frame = map_frame_param.as_string();
            lidar_frame = lidar_frame_param.as_string();
            voxel_leaf_size = float(voxel_leaf_size_param.as_double());
            pcl_data_path = pcl_data_path_param.as_string();
            x_filter_min = x_filter_min_param.as_double();
            x_filter_max = x_filter_max_param.as_double();
            y_filter_min = y_filter_min_param.as_double();
            y_filter_max = y_filter_max_param.as_double();
            z_filter_min = z_filter_min_param.as_double();
            z_filter_max = z_filter_max_param.as_double();
            x_inv_filter_min = x_inv_filter_min_param.as_double();
            x_inv_filter_max = x_inv_filter_max_param.as_double();
            y_inv_filter_min = y_inv_filter_min_param.as_double();
            y_inv_filter_max = y_inv_filter_max_param.as_double();
            z_inv_filter_min = z_inv_filter_min_param.as_double();
            z_inv_filter_max = z_inv_filter_max_param.as_double();
            plane_max_iter = plane_max_iter_param.as_int();
            plane_dist_thresh = plane_dist_thresh_param.as_double();
            cluster_tol = cluster_tol_param.as_double();
            cluster_min_size = cluster_min_size_param.as_int();
            cluster_max_size = cluster_max_size_param.as_int();

            /*
             * SET UP SUBSCRIBER
             */
            RCLCPP_INFO(this->get_logger(), "Setting up subscriber");

            cloud_subscriber_ =
                this->create_subscription<sensor_msgs::msg::PointCloud2>(
                    cloud_topic, 1, std::bind(&PerceptionNode::cloud_callback, this, std::placeholders::_1));

            /*
             * SET UP TF
             */
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
            br = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            tf_writer();
        }

    private:
        /** \brief The PCL implementation used. */
        pcl::PCDWriter impl_;

        /*
         * LISTEN FOR PointCloud2
         */

        void cloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr recent_cloud)
        {

            RCLCPP_INFO(this->get_logger(), "Cloud service called; getting a PointCloud2 on topic %s", cloud_topic.c_str());
            // Check if the point cloud is valid
            if (recent_cloud->data.empty()) {
                RCLCPP_WARN(get_logger(), "Received empty point cloud, skipping processing");
                return;
            }

             // Convert from ROS message to PCL point cloud
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
             pcl::fromROSMsg(*recent_cloud, *pcl_cloud);

              // Check if the point cloud is valid
              if (pcl_cloud->size() == 0) {
                RCLCPP_WARN(get_logger(), "Received point cloud with zero points, skipping processing");
                return;
                }


            /* ========================================
             * Fill Code: CROPBOX (Optional)
             * ========================================*/
            pcl::PointCloud<pcl::PointXYZ> cloud;
            pcl::fromROSMsg(*recent_cloud, cloud);
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>(cloud));
            pcl::PointCloud<pcl::PointXYZ> xyz_filtered_cloud;
            pcl::CropBox<pcl::PointXYZ> crop1;
            crop1.setInputCloud(cloud_ptr);
            Eigen::Vector4f min_point_1 = Eigen::Vector4f(x_filter_min, y_filter_min, z_filter_min, 0);
            Eigen::Vector4f max_point_1 = Eigen::Vector4f(x_filter_max, y_filter_max, z_filter_max, 0);
            crop1.setMin(min_point_1);
            crop1.setMax(max_point_1);
            crop1.filter(xyz_filtered_cloud);

            pcl::CropBox<pcl::PointXYZ> crop2;
            pcl::PointCloud<pcl::PointXYZ>::Ptr filter1_cloud(new pcl::PointCloud<pcl::PointXYZ>(xyz_filtered_cloud));
            pcl::PointCloud<pcl::PointXYZ> xyz_inv_filtered_cloud;
            crop2.setInputCloud(filter1_cloud);
            crop2.setNegative (true);
            Eigen::Vector4f min_point_2 = Eigen::Vector4f(x_inv_filter_min, y_inv_filter_min, z_inv_filter_min, 0);
            Eigen::Vector4f max_point_2 = Eigen::Vector4f(x_inv_filter_max, y_inv_filter_max, z_inv_filter_max, 0);
            crop2.setMin(min_point_2);
            crop2.setMax(max_point_2);
            crop2.filter(xyz_inv_filtered_cloud);


            /*
             * TRANSFORM PointCloud2 FROM LIDAR FRAME TO MAP FRAME
             */
            geometry_msgs::msg::TransformStamped stransform;
            try
            {
                    stransform = tf_buffer_->lookupTransform(map_frame, lidar_frame,
                                                             recent_cloud -> header.stamp, tf2::durationFromSec(0.2));

            }
            catch (const tf2::TransformException & ex)
            {
                RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
                return;
                }

            try
            {

                std::string fname;
                
                fname = pcl_data_path + boost::lexical_cast<std::string>(recent_cloud -> header.stamp.nanosec) + ".pcd";

                Eigen::Vector4f origin = Eigen::Vector4f(stransform.transform.translation.x, stransform.transform.translation.y, stransform.transform.translation.z, 0.0f);
                Eigen::Quaternionf orientation = Eigen::Quaternionf(stransform.transform.rotation.w, stransform.transform.rotation.x, stransform.transform.rotation.y, stransform.transform.rotation.z);
                pcl::PCLPointCloud2 point_cloud2;
                // RCLCPP_INFO(this->get_logger(), "Transformation: %f, %f, %f,  w: %f, x: %f, y: %f, z: %f", origin[0], origin[1], origin[2], orientation.w(), orientation.x(), orientation.y(), orientation.z());
                // pcl::PCLPointCloud2::Ptr offground_cloud_2D(new pcl::PCLPointCloud2);
                pcl::toPCLPointCloud2(xyz_inv_filtered_cloud, point_cloud2);
                // pcl::PCLPointCloud2::Ptr point_cloud2_ptr(point_cloud2);
                    
                impl_.write(fname, point_cloud2, origin, orientation, false);


                this->publishPointCloud(filtered_cloud_publisher_, xyz_inv_filtered_cloud);

        }
           catch (const pcl::IOException & ex) {
                RCLCPP_WARN(this->get_logger(), "Exception thrown during PCL processing: %s", ex.what());
                return;
        }
    }

        void publishPointCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher,
                               pcl::PointCloud<pcl::PointXYZ> point_cloud)
        {

            sensor_msgs::msg::PointCloud2::SharedPtr pc2_cloud(new sensor_msgs::msg::PointCloud2);
            pcl::toROSMsg(point_cloud, *pc2_cloud);
            pc2_cloud->header.frame_id = world_frame;
            pc2_cloud->header.stamp = this->get_clock()->now();
            publisher->publish(*pc2_cloud);
        }

        void tf_writer()
        {
            geometry_msgs::msg::TransformStamped utm_transform;
            try
            {
                utm_transform = tf_buffer_->lookupTransform(world_frame, map_frame,
                                                            tf2::TimePointZero, tf2::durationFromSec(10.0));
                std::ofstream f;
                f.open(pcl_data_path + "transform.txt");
                f << utm_transform << std::endl;

                f.close();
                

            }
            catch (const tf2::TransformException & ex)
            {
                RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
                std::ofstream f;
                f.open(pcl_data_path + "transform.txt");
                f << "0.0,0.0,0.0,0.0,0.0,0.0,1.0" << std::endl;

                f.close();
                

            }

        }

        // void savePCD()
        // {
        //     std::string fname;
        //     if (file_name_.empty()) {
        //         fname = boost::lexical_cast<std::string>(cloud->header.stamp.toSec()) + ".pcd";
        //     } else {
        //         fname = file_name_;
        //     }
        //     impl_.write(
        //         fname, pcl_cloud, Eigen::Vector4f::Zero(),
        //         Eigen::Quaternionf::Identity(), binary_mode_);
        // }

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscriber_;

        /*
         * Publishers
         */
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_cloud_publisher_;

        /*
         * Parameters
         */
        std::string cloud_topic;
        std::string world_frame;
        std::string map_frame;
        std::string lidar_frame;
        std::string pcl_data_path;
        float voxel_leaf_size;
        float x_filter_min;
        float x_filter_max;
        float y_filter_min;
        float y_filter_max;
        float z_filter_min;
        float z_filter_max;
        float x_inv_filter_min;
        float x_inv_filter_max;
        float y_inv_filter_min;
        float y_inv_filter_max;
        float z_inv_filter_min;
        float z_inv_filter_max;
        int plane_max_iter;
        float plane_dist_thresh;
        float cluster_tol;
        int cluster_min_size;
        int cluster_max_size;

        /*
         * TF
         */
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> br;
};


int main(int argc, char *argv[])
{
    /*
     * INITIALIZE ROS NODE
     */
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PerceptionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
