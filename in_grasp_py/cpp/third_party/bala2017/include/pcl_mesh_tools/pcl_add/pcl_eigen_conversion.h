// Contains simple functions to convert pcl data to eigen

// debug header:
#include <pcl_mesh_tools/debug.h>  // [port] made absolute

#include<iostream>

// Pcl library headers:
// [port] PCL visualizer removed (unused here): #include <pcl/visualization/pcl_visualizer.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/conditional_removal.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <boost/format.hpp>  // [port] came in through the ROS headers
#define FILE_OPEN_ERROR(fname) throw runtime_error( (boost::format("couldn't open %s")%fname).str() )
// Eigen library for vectors and matrices:
#include <Eigen/Dense>
#include <Eigen/Geometry>

// Convex decomposition header files:
#include "sphere_sampling.hpp"
#include "convexdecomp.hpp"

// pcl_ros header:
// [port] ROS removed: #include <pcl_ros/point_cloud.h>
// [port] ROS removed: #include <pcl_ros/transforms.h>

// ros tf:
// [port] ROS removed: #include <tf/transform_listener.h>

using namespace Eigen;
using namespace std;
using namespace pcl;

// TODO: Make this class as a template to work with any pcl::point type
class pclEigen
{
 public:
  void init();
  // load ply file into eigen vector of vector3D:
  void loadPLY(std::string,vector<Vector3d>&);
  // load ply into pointcloud
  void loadPLY(std::string,PointCloud<pcl::PointXYZ>::Ptr);

  void loadPCD(std::string,PointCloud<pcl::PointXYZ>::Ptr);

  // removing Nans:
  void removenans(pcl::PCLPointCloud2&,float);

  // downsample cloud using voxelgrid filter:
  void downsample_cloud(PointCloud<pcl::PointXYZ>::Ptr,float);

  // transform pointcloud to a different frame:
  // [port] ROS removed: void transform_pointcloud(PointCloud<PointXYZ>::Ptr, string,tf::TransformListener&);

  // Remove points out of the bounding box:
  void bound_cloud(PointCloud<PointXYZ>::Ptr,vector<float>,vector<float>);

  // convex decomposition on pointcloud using HACD:
  // returns an array of vec3 points
  // TODO: 1. Add arg to return colored pointcloud
  void convex_decomp(PointCloud<pcl::PointXYZ>::Ptr, vector<vector<Vector3d>>&,float);

  

  
  
 private:
  // Variable initialization
  PCLPointCloud2 _cloud_pcl2 ;//(new typename pcl::PointCloud<pcl::PointXYZ>);
  PointCloud<pcl::PointXYZ>::Ptr _cloud;// (new typename pcl::PointCloud<pcl::PointXYZ>);

  vector<vector<int> > label2inds;    
  MatrixXf _dirs;

};
