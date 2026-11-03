#include <ll4ma_collision_wrapper/libs/fcl/collision_checker.h>

#include <algorithm>
#include <stdexcept>
namespace fcl_ccheck
{
collisionChecker::collisionChecker()
{
  
}

void collisionChecker::loadModelPLY(const string &file_name, Model* obj)
{
  // Not vendored: the original reads the PLY with PCL (_pcl_eigen.loadPLY). Unused by handEnv.
  throw std::runtime_error("collisionChecker::loadModelPLY needs PCL and is not vendored");
}

CollisionObjectd* collisionChecker::createCollObj(Model* obj, Matrix4d &T)
{
  // create pose instance:
  // pose is [x,y,z, tx,ty,tz]
  Transform3d pose(T);
  
  // fcl requires a shared ptr
  std::shared_ptr<Model> model(obj);

  CollisionObjectd* c_1= new CollisionObjectd(model,pose);
  return c_1;
}

void collisionChecker::checkCollision(CollisionObjectd* obj_1, CollisionObjectd* obj_2,CollisionResultd &result)
{
  CollisionRequest<double> request;
  // result will be returned via the collision result structure
  // perform collision test
  collide(obj_1, obj_2, request, result);
  
}

void collisionChecker::checkCollision(CollisionObjectd* obj_1, CollisionObjectd* obj_2,coll_data &result)
{
  CollisionResultd res;
  checkCollision(obj_1,obj_2,res);
  result.collision=res.isCollision();
}


void collisionChecker::checkCollision(CollisionObjectd* obj_1, vector<CollisionObjectd*> obj_2, CollisionResultd &result)
{
  // return the data at first instance of a collisiond
  for(int i=0;i<obj_2.size();++i)
  {
    //auto* cdata = static_cast<DistanceData<S>*>(cdata_);

    //CollisionData<S> cdata;
    CollisionRequest<double> request(1000,true);
    CollisionResult<double> res;
    
    
    collide(obj_1, obj_2[i], request, res);
    
    //cerr<<result.isCollision()<<endl;
    if(result.isCollision())
    {
      result=res;
      break;
    }
    result=res;
  }
   
}

void collisionChecker::checkCollision(CollisionObjectd* obj_1,vector<CollisionObjectd*> env_arr, coll_data &result)
{
  CollisionResultd res;
  checkCollision(obj_1,env_arr,res);
  result.collision=res.isCollision();
}

void collisionChecker::signedDistance(CollisionObjectd* obj_1, CollisionObjectd* obj_2, DistanceResultd &result)
{
  // Port note: the original asked FCL for the signed distance directly (enable_signed_distance,
  // GST_LIBCCD). FCL 0.7's libccd EPA segfaults (ComputeVisiblePatchRecursive) when one shape lies
  // inside the other, e.g. a 2 mm octree box inside a fingertip sphere, which the relocation's contact
  // constraint produces on purpose. Same quantity, computed robustly: the distance when separated,
  // minus the penetration depth when colliding (FCL's analytic sphere-box / SAT box-box contacts).
  // Witness points are oriented as EPA's: p2 - p1 points from the object back into the link.
  DistanceRequest<double> request;
  request.enable_nearest_points=true;
  request.gjk_solver_type=GST_LIBCCD;
  distance(obj_1, obj_2, request, result);
  if(result.min_distance>0.0)
  {
    return;
  }
  CollisionRequest<double> c_request(100, true);
  CollisionResult<double> c_result;
  collide(obj_1, obj_2, c_request, c_result);
  if(!c_result.isCollision())
  {
    return;  // touching
  }
  int deepest=0;
  for(int i=1;i<int(c_result.numContacts());++i)
  {
    if(c_result.getContact(i).penetration_depth>c_result.getContact(deepest).penetration_depth)
    {
      deepest=i;
    }
  }
  const Contact<double> &c=c_result.getContact(deepest);
  result.min_distance=-c.penetration_depth;
  result.nearest_points[0]=c.pos+0.5*c.penetration_depth*c.normal;
  result.nearest_points[1]=c.pos-0.5*c.penetration_depth*c.normal;
}

void collisionChecker::signedDistance(CollisionObjectd* obj_1, CollisionObjectd* obj_2, coll_data &result)
{
  DistanceResultd res;
  signedDistance(obj_1,obj_2,res);
  
  result.distance=res.min_distance;
  if(result.distance<0.0)
  {
    result.collision=1;
  }
  else
  {
    result.collision=0;
  }
  result.p1=res.nearest_points[0];
  result.p2=res.nearest_points[1];
}

void collisionChecker::signedDistance(CollisionObjectd* obj_1, vector<CollisionObjectd*> obj_2, DistanceResultd &result)
{
  // Port note: the original computed the signed distance to every box and kept the smallest. With a
  // 2 mm octree that is ~10^4 GJK queries per link, too slow inside the optimizer. Same result here:
  // a box's AABB distance is a lower bound on its distance, so boxes are visited in order of that
  // bound until none can beat the current minimum (all overlapping boxes are still checked).
  obj_1->computeAABB();
  const AABBd &aabb_1 = obj_1->getAABB();
  std::vector<std::pair<double, int>> order;
  order.reserve(obj_2.size());
  for(int i=0;i<obj_2.size();++i)
  {
    order.emplace_back(aabb_1.distance(obj_2[i]->getAABB()), i);
  }
  std::sort(order.begin(), order.end());
  double mdist=1000.0;
  int idx=0;
  for(const auto &lb_i : order)
  {
    // A positive bound can't beat the minimum once it exceeds it; overlapping boxes (bound 0) can
    // still penetrate deeper, so all of them are checked.
    if(lb_i.first>0.0 && lb_i.first>mdist)
    {
      break;
    }
    int i=lb_i.second;
    DistanceResult<double> res;
    signedDistance(obj_1,obj_2[i],res);
    if(res.min_distance<mdist)
    {
      result=res;
      mdist=res.min_distance;
      idx=i;
    }
  }
  // Port note: the FCL of 2018 returned nearest points in each object's frame, so they were
  // transformed to the world frame here. FCL >= 0.6 returns them in the world frame already.
  //result.nearest_points[0]=obj_1->getTransform()*result.nearest_points[0];
  //result.nearest_points[1]=obj_2[idx]->getTransform()*result.nearest_points[1];
  (void)idx;
}
void collisionChecker::signedDistance(CollisionObjectd* obj_1, vector<CollisionObjectd*> obj_2, vector<DistanceResultd> &result)
{
  double mdist=1000.0;
  result.resize(obj_2.size());
  for(int i=0;i<obj_2.size();++i)
  {
    signedDistance(obj_1, obj_2[i],result[i]);
  }
}

void collisionChecker::signedDistance(CollisionObjectd* obj_1,vector<CollisionObjectd*> env_arr, coll_data &result)
{
  DistanceResultd res;
  signedDistance(obj_1,env_arr,res);
  
  result.distance=res.min_distance;
  if(result.distance<0.0)
  {
    result.collision=1;
  }
  else
  {
    result.collision=0;
  }
  result.p1=res.nearest_points[0];
  result.p2=res.nearest_points[1];
}
void collisionChecker::signedDistance(CollisionObjectd* obj_1,vector<CollisionObjectd*> env_arr, vector<coll_data> &result)
{
  vector<DistanceResultd> res;
  signedDistance(obj_1,env_arr,res);

  result.resize(res.size());
  for(int i=0;i<res.size();++i)
  {
    result[i].distance=res[i].min_distance;
    if(result[i].distance<0.0)
    {
      result[i].collision=1;
    }
    else
    {
      result[i].collision=0;
    }
    result[i].p1=res[i].nearest_points[0];
    result[i].p2=res[i].nearest_points[1];
  }
}
void collisionChecker::generateBoxesFromOctomap(std::vector<CollisionObject<double>*>& boxes, OcTree<double> tree)
{
  typedef double S;

  std::vector<std::array<S, 6> > boxes_ = tree.toBoxes();

  for(std::size_t i = 0; i < boxes_.size(); ++i)
  {
    S x = boxes_[i][0];
    S y = boxes_[i][1];
    S z = boxes_[i][2];
    S size = boxes_[i][3];
    S cost = boxes_[i][4];
    S threshold = boxes_[i][5];

    Box<S>* box = new Box<S>(size, size, size);
    //cerr<<cost<<" "<<threshold<<endl;
    box->cost_density = cost;
    box->threshold_occupied = threshold;//threshold;
    CollisionObject<S>* obj = new CollisionObject<S>(std::shared_ptr<CollisionGeometry<S>>(box), Transform3<S>(Translation3<S>(fcl::Vector3<S>(x, y, z))));
    //cerr<<obj->isFree()<<" "<<obj->isOccupied()<<endl;
    boxes.push_back(obj);
  }


}

CollisionObjectd* collisionChecker::loadBoxShape(double lx, double ly, double lz, Matrix4d &T)
{
  std::shared_ptr<fcl::CollisionGeometry<double>> boxGeometry (new fcl::Box<double> (lx,ly,lz));
  Transform3d pose(T);
  fcl::CollisionObject<double>* box = new CollisionObject<double>(boxGeometry, pose);
  return box;
}

CollisionObjectd* collisionChecker::loadCylinderShape(double radius, double lz,Matrix4d &T)
{
  std::shared_ptr<fcl::CollisionGeometry<double>> cylGeometry (new fcl::Cylinder<double> (radius,lz));
  Transform3d pose(T);
  fcl::CollisionObject<double>* cyl = new CollisionObject<double>(cylGeometry, pose);
  return cyl;
}

CollisionObjectd* collisionChecker::loadSphereShape(double radius, Matrix4d &T)
{
  // we create a collision geometry(parent) from a shapebase(derived), object is sliced!
  std::shared_ptr<fcl::CollisionGeometry<double>> sphGeometry (new fcl::Sphere<double> (radius));
  Transform3d pose(T);
  fcl::CollisionObject<double>* sph = new CollisionObject<double>(sphGeometry, pose);
  return sph;
}

vector<CollisionObjectd*> collisionChecker::loadOctreeCollObj(octomap::OcTree* tree)
{
  //octomap::OcTree temp_tree=*tree;
  typedef double S;
  OcTree<S>* oc_tree = new OcTree<S>(std::shared_ptr<const octomap::OcTree>(tree));
  Eigen::Matrix4d T;
  T.setIdentity();
  
  std::vector<CollisionObject<S>*> boxes;

  generateBoxesFromOctomap(boxes, *oc_tree);
  return boxes;
}

void collisionChecker::readLinkShapes(string &urdf_txt,vector<string> &link_names, vector<CollisionObjectd*> &c_objs, vector<Transform3d> &link_offsets)
{
  urdf::Model model;
  if (!model.initString(urdf_txt))
  {
    ROS_ERROR("Failed to parse urdf file");
  }
  c_objs.resize(link_names.size());
  link_offsets.resize(link_names.size());
  
  // TODO assert when link name is non existent in the urdf 
  for(int i=0; i<link_names.size();++i)
  {
    // get geometry type: 0=sphere, 1=box, 2=cylinder, 3=mesh
    urdf::LinkConstSharedPtr link = model.getLink(link_names[i]);

    // store link collision offset:
    urdf::Pose p=link->collision->origin;

    link_offsets[i].setIdentity();
    Eigen::Quaterniond q(p.rotation.w,p.rotation.x,p.rotation.y,p.rotation.z);
    link_offsets[i].rotate(q);

    Eigen::Vector3d pos(p.position.x,p.position.y,p.position.z);
    link_offsets[i].translate(pos);
    // build tranform3d from pose:


    
    int type=link->collision->geometry->type;
    Matrix4d T;
    T.setIdentity();

    if(type==0)
    {
      urdf::SphereSharedPtr sph =std::dynamic_pointer_cast<urdf::Sphere>(link->collision->geometry);
      double r=sph->radius;
      c_objs[i]=loadSphereShape(r,T);
    }

    else if(type==1)
    {
      urdf::BoxSharedPtr box =std::dynamic_pointer_cast<urdf::Box>(link->collision->geometry);
      double x=box->dim.x;
      double y=box->dim.y;
      double z=box->dim.z;

      c_objs[i]=loadBoxShape(x,y,z,T);

    }
    else if(type==2)
    {
      urdf::CylinderSharedPtr cylinder =std::dynamic_pointer_cast<urdf::Cylinder>(link->collision->geometry);
      double r=cylinder->radius;
      double lz=cylinder->length;
      c_objs[i]=loadCylinderShape(r,lz,T);
    }
    else if(type==3)
    {
      cerr<<"Link : "<<link_names[i]<<" has a mesh, only primitive shapes are supported!!Exiting!!"<<endl;
      assert(type<3);
    }
    //cerr<<type<<endl;
  }
  //cerr<<c_objs[0]->getTranslation()<<endl;
}

void collisionChecker::update_pose(CollisionObjectd* obj, vector<double> &pose)
{
  Quaterniond q(pose[6],pose[3],pose[4],pose[5]);// fcl quaternion(w,x,y,z)
  Vector3d p(pose[0],pose[1],pose[2]);
  obj->setTransform(q,p);
  obj->computeAABB();  // port note: AABBs are used by signedDistance's pruning
}
void collisionChecker::update_pose(CollisionObjectd* obj, Transform3d &pose)
{
  obj->setTransform(pose);
  obj->computeAABB();  // port note: AABBs are used by signedDistance's pruning
}

void collisionChecker::update_pose(vector<CollisionObjectd*> &obj, vector<double> &pose)
{
  Quaterniond q(pose[6],pose[3],pose[4],pose[5]);// fcl quaternion(w,x,y,z)
  Vector3d p(pose[0],pose[1],pose[2]);
  for(int i=0;i<obj.size();++i)
  {
    obj[i]->setTransform(q,p);
    obj[i]->computeAABB();  // port note: AABBs are used by signedDistance's pruning
  }
}
void collisionChecker::update_pose(vector<CollisionObjectd*> &obj, vector<vector<double>> &pose)
{
  // TODO: optimize initialization
  assert(obj.size()==pose.size());
  for(int i=0;i<obj.size();++i)
  {
    Quaterniond q(pose[i][6],pose[i][3],pose[i][4],pose[i][5]);// fcl quaternion(w,x,y,z)
    Vector3d p(pose[i][0],pose[i][1],pose[i][2]);
    obj[i]->setTransform(q,p);
    obj[i]->computeAABB();  // port note: AABBs are used by signedDistance's pruning
  }
}

void collisionChecker::update_pose(vector<CollisionObjectd*> &obj, vector<Transform3d> &pose)
{
  // TODO: optimize initialization
  assert(obj.size()==pose.size());
  for(int i=0;i<obj.size();++i)
  {
    obj[i]->setTransform(pose[i]);
    obj[i]->computeAABB();  // port note: AABBs are used by signedDistance's pruning
  }
}

void collisionChecker::store_offsets(vector<CollisionObjectd*> &obj, vector<Transform3d> &offsets)
{
  offsets.resize(obj.size());
  for(int i=0;i<obj.size();++i)
  {
    offsets[i]=obj[i]->getTransform();
  }
}
  
void collisionChecker::add_offsets(vector<Transform3d> &offsets, vector<vector<double>> &poses, vector<Transform3d> &out_poses)
{
  
  out_poses.resize(poses.size());
  // TODO: this is making the computations slower, find a better way!!!
  //Quaterniond q;
  //Vector3d p;
  for(int i=0;i<out_poses.size();++i)
  {
    Quaterniond q(poses[i][6],poses[i][3],poses[i][4],poses[i][5]);// fcl quaternion(w,x,y,z)
    Vector3d p(poses[i][0],poses[i][1],poses[i][2]);
    out_poses[i].setIdentity();
    out_poses[i].translate(p);
    out_poses[i].rotate(q);

    out_poses[i]=out_poses[i]*offsets[i];
  }
  
}
void collisionChecker::add_offsets(vector<Transform3d> &offsets, vector<double> &pose, vector<Transform3d> &out_poses)
{
  
  out_poses.resize(offsets.size());
  // TODO: this is making the computations slower, find a better way!!!
  //Quaterniond q;
  //Vector3d p;
  Quaterniond q(pose[6],pose[3],pose[4],pose[5]);// fcl quaternion(w,x,y,z)
  Vector3d p(pose[0],pose[1],pose[2]);

  for(int i=0;i<out_poses.size();++i)
  {
    out_poses[i].setIdentity();
    out_poses[i].translate(p);
    out_poses[i].rotate(q);

    out_poses[i]=out_poses[i]*offsets[i];
  }
  
}

void collisionChecker::add_offsets(Transform3d &offset, vector<double> &pose, Transform3d &out_pose)
{
  Quaterniond q(pose[6],pose[3],pose[4],pose[5]);// fcl quaternion(w,x,y,z)
  Vector3d p(pose[0],pose[1],pose[2]);
  out_pose.setIdentity();
  out_pose.translate(p);
  out_pose.rotate(q);

  out_pose=out_pose*offset;

}

}
