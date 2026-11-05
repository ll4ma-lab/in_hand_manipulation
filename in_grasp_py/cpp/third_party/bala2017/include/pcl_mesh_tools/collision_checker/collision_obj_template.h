struct obj_t
{
  ccd_vec3_t pos;
  
  ccd_quat_t quat;
  vector<Vector3d> vertices;
};

struct collision_data
{
  bool collision;// collision if true
  Vector3d point;// closest point on object
  Vector3d dir;// direction of vector from point to object 2
  float distance;// distance from closest point to object 2
};
  
