// Reuse OCCT classifiers for a batch of points around the socket ceilings.
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Lin.hxx>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <string>
#include <algorithm>

int main(int argc,char** argv) {
    if(argc!=4) return 2;
    BRep_Builder builder;
    TopoDS_Shape source,result;
    if(!BRepTools::Read(source,argv[1],builder) ||
       !BRepTools::Read(result,argv[2],builder)) return 3;
    BRepClass3d_SolidClassifier original(source), changed(result);
    IntCurvesFace_ShapeIntersector ray;
    ray.Load(result,1e-7);
    std::ifstream input(argv[3]);
    std::string key;
    double y,z,ox,oy,oz,px,py,pz,dx,dy,dz;
    std::cout<<std::setprecision(12);
    while(input>>key>>y>>z>>ox>>oy>>oz>>px>>py>>pz>>dx>>dy>>dz) {
        gp_Dir axis(dx,dy,dz);
        gp_Pnt old(ox,oy,oz),point(px,py,pz);
        original.Perform(old.Translated(gp_Vec(axis)*.02),1e-6);
        if(original.State()!=TopAbs_IN) continue;
        changed.Perform(point.Translated(gp_Vec(axis)*.02),1e-6);
        bool inside=changed.State()==TopAbs_IN;
        double width=-1;
        if(inside) {
            ray.Perform(gp_Lin(point,axis),.005,20);
            if(ray.IsDone()) for(int i=1;i<=ray.NbPnt();++i) {
                double distance=ray.WParameter(i);
                if(distance>.005 && (width<0 || distance<width)) width=distance;
            }
        }
        std::cout<<key<<' '<<y<<' '<<z<<' '<<inside<<' '<<width<<'\n';
    }
    return 0;
}
