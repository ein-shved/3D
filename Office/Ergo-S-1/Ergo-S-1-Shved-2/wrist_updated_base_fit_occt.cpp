#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRepLib_CheckCurveOnSurface.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <GeomProjLib.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom2d_Curve.hxx>
#include <gp_Vec2d.hxx>
#include <iostream>
#include <algorithm>
#include <cmath>

int main(int argc,char**argv){
    if(argc!=3)return 2;
    try{
        BRep_Builder builder;
        TopoDS_Shape shape;
        if(!BRepTools::Read(shape,argv[1],builder))return 3;
        for(TopExp_Explorer f(shape,TopAbs_FACE);f.More();f.Next()){
            auto face=TopoDS::Face(f.Current());
            if(BRepAdaptor_Surface(face).GetType()!=GeomAbs_Cylinder)continue;
            for(TopExp_Explorer e(face,TopAbs_EDGE);e.More();e.Next()){
                auto edge=TopoDS::Edge(e.Current());double first,last;
                auto curve=BRep_Tool::Curve(edge,first,last);
                if(Handle(Geom_Ellipse)::DownCast(curve).IsNull())continue;
                double pa,pb;auto old=BRep_Tool::CurveOnSurface(edge,face,pa,pb);
                double tolerance=1e-10;
                auto projected=GeomProjLib::Curve2d(curve,first,last,BRep_Tool::Surface(face),tolerance);
                if(projected.IsNull())return 8;
                const double midpoint=(first+last)/2;
                const double shift=std::round((old->Value(midpoint).X()-projected->Value(midpoint).X())/(2*M_PI))*2*M_PI;
                projected->Translate(gp_Vec2d(shift,0));
                builder.UpdateEdge(edge,projected,face,BRep_Tool::Tolerance(edge));
                builder.SameParameter(edge,false);
                BRepLib::SameParameter(edge,1e-9);
            }
        }
        BRepLib::SameParameter(shape,1e-6,true);
        double largest=0;
        int fi=0;
        for(TopExp_Explorer f(shape,TopAbs_FACE);f.More();f.Next()){
            ++fi;auto face=TopoDS::Face(f.Current());int ei=0;
            for(TopExp_Explorer e(face,TopAbs_EDGE);e.More();e.Next()){
                ++ei;auto edge=TopoDS::Edge(e.Current());
                if(BRep_Tool::Degenerated(edge))continue;
                BRepLib_CheckCurveOnSurface check(edge,face);check.Perform();
                if(!check.IsDone())return 4;
                const double err=check.MaxDistance();
                largest=std::max(largest,err);
                if(err>.006){std::cout<<"EXCESSIVE_FIT "<<fi<<" "<<ei<<" "<<err<<std::endl;return 5;}
                if(err>BRep_Tool::Tolerance(edge)+1e-7)builder.UpdateEdge(edge,err*1.001+1e-7);
            }
        }
        if(!BRepCheck_Analyzer(shape).IsValid())return 6;
        BRepTools::Write(shape,argv[2]);
        std::cout<<"maximum_curve_fit_error_mm="<<largest<<std::endl;
        return 0;
    }catch(const Standard_Failure& e){std::cerr<<e.GetMessageString()<<std::endl;return 7;}
}
