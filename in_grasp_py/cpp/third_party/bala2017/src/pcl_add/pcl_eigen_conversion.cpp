#include <pcl_mesh_tools/pcl_add/pcl_eigen_conversion.h>  // [port] made absolute




void pclEigen::loadPLY(std::string file_name,vector<Vector3d>& points)
{
  if (pcl::io::loadPLYFile (file_name, _cloud_pcl2) != 0) FILE_OPEN_ERROR(file_name);

  #ifdef DEBUG
  cerr<<"Loaded ply file into pointcloud2 with size: "<<_cloud_pcl2.data.size()<<endl;
  #endif

  // removing nans:
  removenans(_cloud_pcl2,0);

  PointCloud<PointXYZ>::Ptr temp_cloud(new PointCloud<PointXYZ>);
  _cloud=temp_cloud;
  
  // Convert to pcl pointcloud:
  pcl::fromPCLPointCloud2 (_cloud_pcl2, *_cloud);
  #ifdef DEBUG
  cerr<<"Converted pointcloud2 to pointcloud"<<endl;
  #endif

  // Load cloud into vector:
  for (int j=0; j < _cloud->size(); ++j) {
    points.emplace_back(_cloud->points[j].x,_cloud->points[j].y,_cloud->points[j].z);
  }  
  
}

void pclEigen::loadPLY(std::string file_name,PointCloud<pcl::PointXYZ>::Ptr cloud)
{
  if (pcl::io::loadPLYFile (file_name, _cloud_pcl2) != 0) FILE_OPEN_ERROR(file_name);

  // removing nans:
  removenans(_cloud_pcl2,0);
  
  // Convert to pcl pointcloud:
  pcl::fromPCLPointCloud2 (_cloud_pcl2, *cloud);

}

void pclEigen::loadPCD(std::string file_name,PointCloud<pcl::PointXYZ>::Ptr cloud)
{
  if (pcl::io::loadPCDFile (file_name, _cloud_pcl2) != 0) FILE_OPEN_ERROR(file_name);

  // removing nans:
  removenans(_cloud_pcl2,0);
  
  // Convert to pcl pointcloud:
  pcl::fromPCLPointCloud2 (_cloud_pcl2, *cloud);
  
}

void pclEigen::convex_decomp(PointCloud<pcl::PointXYZ>::Ptr cloud, vector<vector<Vector3d>>& objects,float vsize)
{
  #ifdef DEBUG
  cerr<<"Running Convex decomp"<<endl;
  #endif


  label2inds.clear();
  // Perform convex decomposition on pointcloud
  ConvexDecomp(cloud, _dirs, vsize, &label2inds, NULL);
  #ifdef DEBUG
  cerr<<"Convex Decomp done"<<endl;
  #endif


  // Store objects as list of objects:
  
  typedef pair<int,int> IntPair;
  vector< IntPair > size_label;
  for (int i=0; i < label2inds.size(); ++i) {
    size_label.push_back(IntPair(-label2inds[i].size(), i));
  }

  std::sort(size_label.begin(), size_label.end());

  vector<Vector3d> vertices;
  objects.clear();

  for(int i=0;i<size_label.size();++i)
    {
      vertices.clear();
      int label = size_label[i].second;
  
  
      for (int j=0; j < label2inds[label].size(); ++j)
	{
	  PointXYZ  oldpt = cloud->points[label2inds[label][j]];
	  vertices.emplace_back(oldpt.x,oldpt.y,oldpt.z);
	}
  
      objects.emplace_back(vertices);
    }
    
}
void pclEigen::init()
{
  _dirs = getSpherePoints(1);
}

void pclEigen::removenans(pcl::PCLPointCloud2& cloud, float fillval=0) {
  int npts = cloud.width * cloud.height;
  for (int i=0; i < npts; ++i) {
    float* ptdata = (float*)(cloud.data.data() + cloud.point_step * i);
    for (int j=0; j < 3; ++j) {
      if (!isfinite(ptdata[j])) ptdata[j] = fillval;
    }
  }
}

void pclEigen::downsample_cloud(PointCloud<PointXYZ>::Ptr cloud,float vsize)
{
  pcl::VoxelGrid<PointXYZ > sor;
  sor.setInputCloud (cloud);
  sor.setLeafSize (vsize, vsize, vsize);
  sor.filter (*cloud);
}
void pclEigen::bound_cloud(PointCloud<PointXYZ>::Ptr cloud,vector<float> min_,vector<float> max_)
{
  // Remove points that are out of the bounding box:

 
  // Use conditional filtering
  pcl::ConditionAnd<pcl::PointXYZ>::Ptr range_cond (new   pcl::ConditionAnd<pcl::PointXYZ> ());
  
  range_cond->addComparison (pcl::FieldComparison<pcl::PointXYZ>::ConstPtr (new
      pcl::FieldComparison<pcl::PointXYZ> ("x", pcl::ComparisonOps::GT, min_[0])));
  
  range_cond->addComparison (pcl::FieldComparison<pcl::PointXYZ>::ConstPtr (new
      pcl::FieldComparison<pcl::PointXYZ> ("x", pcl::ComparisonOps::LT,max_[0])));

  range_cond->addComparison (pcl::FieldComparison<pcl::PointXYZ>::ConstPtr (new
      pcl::FieldComparison<pcl::PointXYZ> ("y", pcl::ComparisonOps::GT, min_[1])));
  
  range_cond->addComparison (pcl::FieldComparison<pcl::PointXYZ>::ConstPtr (new
      pcl::FieldComparison<pcl::PointXYZ> ("y", pcl::ComparisonOps::LT,max_[1])));
  range_cond->addComparison (pcl::FieldComparison<pcl::PointXYZ>::ConstPtr (new
      pcl::FieldComparison<pcl::PointXYZ> ("z", pcl::ComparisonOps::GT, min_[2])));
  
  range_cond->addComparison (pcl::FieldComparison<pcl::PointXYZ>::ConstPtr (new
      pcl::FieldComparison<pcl::PointXYZ> ("z", pcl::ComparisonOps::LT,max_[2])));


  // build the filter
  pcl::ConditionalRemoval<pcl::PointXYZ> condrem;
  condrem.setCondition (range_cond);
  condrem.setInputCloud (cloud);
  //condrem.setKeepOrganized(true);
  // apply filter
  condrem.filter (*cloud);
  
 
}

#if 0  // [port] ROS tf transform removed
void pclEigen::transform_pointcloud(PointCloud<PointXYZ>::Ptr cloud, string target_frame,tf::TransformListener &tf_listener)
{

  pcl_ros::transformPointCloud(target_frame,*cloud,*cloud,tf_listener);

}
#endif
