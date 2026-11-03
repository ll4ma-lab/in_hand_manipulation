struct coll_data
{
  bool collision;// collision if true
  Vector3d p1;// closest point on object 1
  Vector3d p2;// closest point on object 2
  double distance;// signed distance between obj1 and obj2 (-ve when in collision)
};
