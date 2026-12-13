#include <BRepTools.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <iostream>
#include <vector>
int main(int argc,char**argv){
 if(argc!=3)return 2;
 try {
  TopoDS_Shape shape;BRep_Builder builder;
  if(!BRepTools::Read(shape,argv[1],builder))return 3;
  TopTools_IndexedDataMapOfShapeListOfShape ancestors;
  TopExp::MapShapesAndAncestors(shape,TopAbs_EDGE,TopAbs_FACE,ancestors);
  Handle(BRepTools_ReShape) reshape=new BRepTools_ReShape;
  int count=0,pieces=0;
  for(int ei=1;ei<=ancestors.Extent();++ei){
   TopoDS_Edge edge=TopoDS::Edge(ancestors.FindKey(ei));edge.Orientation(TopAbs_FORWARD);
   double first,last;Handle(Geom_Curve) base=BRep_Tool::Curve(edge,first,last);
   auto bs=Handle(Geom_BSplineCurve)::DownCast(base);
   if(bs.IsNull() || bs->Continuity()!=GeomAbs_C0)continue;
   if(!edge.Location().IsIdentity())return 4;
   std::vector<double> cuts{first};
   for(int k=2;k<bs->NbKnots();k++)
    if(bs->Multiplicity(k)>=bs->Degree() && bs->Knot(k)>first+1e-9 && bs->Knot(k)<last-1e-9)cuts.push_back(bs->Knot(k));
   cuts.push_back(last);
   if(cuts.size()==2)continue;
   TopoDS_Vertex start,end;TopExp::Vertices(edge,start,end);
   TopoDS_Vertex previous=start;
   BRepBuilderAPI_MakeWire wire;
   for(size_t j=1;j<cuts.size();j++){
    auto part=Handle(Geom_BSplineCurve)::DownCast(bs->Copy());part->Segment(cuts[j-1],cuts[j]);
    TopoDS_Vertex next=(j+1==cuts.size())?end:BRepBuilderAPI_MakeVertex(bs->Value(cuts[j])).Vertex();
    BRepBuilderAPI_MakeEdge make(part,previous,next,cuts[j-1],cuts[j]);
    if(!make.IsDone())return 5;
    TopoDS_Edge segment=make.Edge();
    for(TopTools_ListIteratorOfListOfShape it(ancestors.FindFromIndex(ei));it.More();it.Next()){
     auto face=TopoDS::Face(it.Value());double pf,pl;
     auto pc=BRep_Tool::CurveOnSurface(edge,face,pf,pl);
     if(pc.IsNull())return 6;
     Handle(Geom2d_Curve) pcurve=Handle(Geom2d_Curve)::DownCast(pc->Copy());
     auto pbs=Handle(Geom2d_BSplineCurve)::DownCast(pcurve);
     if(!pbs.IsNull()){pbs->Segment(cuts[j-1],cuts[j]);pcurve=pbs;}
     else pcurve=new Geom2d_TrimmedCurve(pcurve,cuts[j-1],cuts[j]);
     builder.UpdateEdge(segment,pcurve,face,BRep_Tool::Tolerance(edge));
    }
    builder.SameParameter(segment,true);builder.SameRange(segment,true);
    wire.Add(segment);previous=next;pieces++;
   }
   if(!wire.IsDone())return 7;
   reshape->Replace(edge,wire.Wire());count++;
  }
  auto result=reshape->Apply(shape);
  if(!BRepCheck_Analyzer(result).IsValid())return 8;
  BRepTools::Write(result,argv[2]);
  std::cout<<"Split "<<count<<" C0 representations into "<<pieces<<" exact curve segments; surfaces unchanged"<<std::endl;
  return 0;
 }catch(Standard_Failure const&e){std::cerr<<e.GetMessageString()<<std::endl;return 9;}
}
