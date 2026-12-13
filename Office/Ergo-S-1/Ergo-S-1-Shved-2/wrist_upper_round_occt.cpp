// Fit native pcurves without moving the rolling-sphere fillet, and preserve
// the analytic green datum at all its shared vertices.
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRepLib_CheckCurveOnSurface.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>
#include <algorithm>
#include <cmath>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 4) return 2;
    try {
        TopoDS_Shape shape, reference;
        BRep_Builder builder;
        if (!BRepTools::Read(shape, argv[1], builder) ||
            !BRepTools::Read(reference, argv[2], builder)) return 3;
        BRepLib::SameParameter(shape, 1e-6, true);
        double largestFit = 0;
        for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
            auto face = TopoDS::Face(f.Current());
            for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
                auto edge = TopoDS::Edge(e.Current());
                if (BRep_Tool::Degenerated(edge)) continue;
                BRepLib_CheckCurveOnSurface check(edge, face);
                check.Perform();
                if (!check.IsDone()) return 4;
                double error = check.MaxDistance();
                largestFit = std::max(largestFit, error);
                if (error > .025) return 5;
                if (error > BRep_Tool::Tolerance(edge) + 1e-7)
                    builder.UpdateEdge(edge, error * 1.001 + 1e-7);
            }
        }
        TopExp_Explorer p(reference, TopAbs_FACE);
        gp_Pln plane = BRepAdaptor_Surface(TopoDS::Face(p.Current())).Plane();
        gp_XYZ normal = plane.Axis().Direction().XYZ(), origin = plane.Location().XYZ();
        TopTools_IndexedMapOfShape vertices;
        int planarFaces = 0;
        for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
            auto face = TopoDS::Face(f.Current());
            BRepAdaptor_Surface support(face);
            if (support.GetType() != GeomAbs_Plane) continue;
            gp_Pln other = support.Plane();
            if (std::abs(other.Axis().Direction().Dot(plane.Axis().Direction())) < 1-1e-12 ||
                plane.Distance(other.Location()) > 1e-8) continue;
            ++planarFaces;
            TopExp::MapShapes(face, TopAbs_VERTEX, vertices);
        }
        if (planarFaces != 1) return 6;
        double largestMove = 0;
        for (int i = 1; i <= vertices.Extent(); ++i) {
            auto vertex = TopoDS::Vertex(vertices(i));
            gp_Pnt point = BRep_Tool::Pnt(vertex);
            double distance = (point.XYZ()-origin).Dot(normal);
            largestMove = std::max(largestMove, std::abs(distance));
            if (std::abs(distance) > .005) return 7;
            builder.UpdateVertex(vertex, gp_Pnt(point.XYZ()-normal*distance),
                                 BRep_Tool::Tolerance(vertex));
        }
        // Same angular envelope as the standard OCCT fillet construction.
        BRepLib::EncodeRegularity(shape, .01);
        if (!BRepCheck_Analyzer(shape).IsValid()) return 8;
        BRepTools::Write(shape, argv[3]);
        std::cout << "maximum_curve_fit_error_mm=" << largestFit << '\n'
                  << "maximum_green_vertex_move_mm=" << largestMove << '\n';
        return 0;
    } catch (const Standard_Failure& error) {
        std::cerr << error.GetMessageString() << '\n';
        return 9;
    }
}
