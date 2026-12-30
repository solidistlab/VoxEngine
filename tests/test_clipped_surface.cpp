#include "voxengine/geom/clipped_surface.h"
#include <iostream>
#include <stdexcept>
void Check(bool b) {if(!b) throw std::runtime_error("surface geometry contract");}
template<class Scalar> void Test() {
  struct Point {Scalar x=0,y=0,z=0;};
  struct Plane {std::array<Scalar,3> normal{0,0,1};Scalar constant=0;};
  struct Surface {Point center{};Plane plane;std::array<Point,8> polygon{};std::size_t polygonCount=0;bool valid=true;};
  const veng::GeometryArithmetic<Scalar> math;
  Point direction{2,0,0};Scalar parameter=0;
  const auto distance=veng::SquaredSegmentDistance(Point{1,3,0},Point{},direction,parameter,math);
  Check(distance==9 && parameter==Scalar(0.5));
  Surface surface;surface.polygonCount=4;
  surface.polygon={Point{-1,-1,0},Point{1,-1,0},Point{1,1,0},Point{-1,1,0}};
  veng::ClipConvexPolygon<Scalar>(surface.polygon,surface.polygonCount,
      [](const auto& p){return p.x;},[&](const auto& a,const auto& b,Scalar ad,Scalar bd){return veng::IntersectPlaneEdge(a,b,ad,bd,math);});
  Check(surface.polygonCount==4);
  for(std::size_t i=0;i<surface.polygonCount;++i)Check(surface.polygon[i].x>=0);
  surface.polygonCount=0;
  const auto closest=veng::ClosestPointOnClippedBox(surface,Point{Scalar(0.25),Scalar(0.25),2},Scalar(1),Scalar(0.5),Scalar(1000),math);
  Check(closest.x==Scalar(0.25) && closest.y==Scalar(0.25) && closest.z==0);
  surface.valid=false;
  Check(veng::SquaredDistanceToClippedBox(surface,Point{},Scalar(1),Scalar(100),Scalar(0.5),Scalar(1000),Scalar(777),0.99,math)==777);
}
int main() {Test<float>();Test<double>();std::cout<<"float/double clipping, segment projection, half-box projection and invalid surface policy passed\n";}
