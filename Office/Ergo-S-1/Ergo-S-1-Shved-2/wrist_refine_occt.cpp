#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRepLib_CheckCurveOnSurface.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <fstream>
#include <iostream>
#include <algorithm>
int main(int argc,char**argv){
 if(argc!=4)return 2;try{
 TopoDS_Shape input;BRep_Builder builder;if(!BRepTools::Read(input,argv[1],builder))return 3;
 ShapeUpgrade_UnifySameDomain unify(input,true,true,true);
 // Permit the small tangent discrepancies of the imported spline segments.
 // The Python caller also requires zero CAD difference in both directions.
 unify.SetSafeInputMode(true);unify.SetLinearTolerance(1e-6);unify.SetAngularTolerance(.003);unify.Build();
 TopoDS_Shape shape=unify.Shape();
 TopTools_IndexedMapOfShape oldFaces,newFaces;TopExp::MapShapes(input,TopAbs_FACE,oldFaces);TopExp::MapShapes(shape,TopAbs_FACE,newFaces);
 std::ofstream mapping(argv[3]);
 for(int j=1;j<=newFaces.Extent();j++){
  bool found=false;
  for(int i=1;i<=oldFaces.Extent();i++){
   bool same=oldFaces(i).IsSame(newFaces(j));
   for(const auto&m:unify.History()->Modified(oldFaces(i)))if(m.IsSame(newFaces(j)))same=true;
   if(same){mapping<<i<<' ';found=true;}
  }
  mapping<<'\n';if(!found){std::cerr<<"Missing face history "<<j<<std::endl;return 4;}
 }
 BRepLib::SameParameter(shape,1e-6,true);
 double largest=0;
 for(TopExp_Explorer f(shape,TopAbs_FACE);f.More();f.Next()){
  auto face=TopoDS::Face(f.Current());
  for(TopExp_Explorer e(face,TopAbs_EDGE);e.More();e.Next()){
   auto edge=TopoDS::Edge(e.Current());if(BRep_Tool::Degenerated(edge))continue;
   BRepLib_CheckCurveOnSurface check(edge,face);check.Perform();if(!check.IsDone())return 5;
   double error=check.MaxDistance();largest=std::max(largest,error);
   if(error>.025){std::cerr<<"Curve fit error "<<error<<std::endl;return 6;}
   if(error+1e-7>BRep_Tool::Tolerance(edge))builder.UpdateEdge(edge,error*1.001+1e-7);
  }
 }
 BRepLib::UpdateTolerances(shape,true);
 std::cout<<"faces "<<oldFaces.Extent()<<" -> "<<newFaces.Extent()<<" max curve error "<<largest<<" valid "<<BRepCheck_Analyzer(shape).IsValid()<<std::endl;
 BRepTools::Write(shape,argv[2]);return 0;
 }catch(Standard_Failure const&e){std::cerr<<e.GetMessageString()<<std::endl;return 7;}
}
