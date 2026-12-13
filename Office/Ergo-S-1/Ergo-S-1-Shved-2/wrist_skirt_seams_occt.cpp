// Heal pcurve representations and join redundant edges only in the skirt.
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRepLib_CheckCurveOnSurface.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <fstream>
#include <iostream>
#include <vector>
#include <algorithm>

static double fitCurves(TopoDS_Shape& shape) {
    BRepLib::SameParameter(shape, 1e-6, true);
    BRep_Builder builder;
    double largest = 0;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
        auto face = TopoDS::Face(f.Current());
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            auto edge = TopoDS::Edge(e.Current());
            if (BRep_Tool::Degenerated(edge)) continue;
            BRepLib_CheckCurveOnSurface check(edge, face);
            check.Perform();
            if (!check.IsDone()) throw Standard_Failure("Curve fit failed");
            const double error = check.MaxDistance();
            largest = std::max(largest, error);
            // Same envelope as the existing imported wrist surfaces.
            if (error > .025) throw Standard_Failure("Curve fit exceeds 0.025 mm");
            if (error > BRep_Tool::Tolerance(edge) + 1e-7)
                builder.UpdateEdge(edge, error * 1.001 + 1e-7);
        }
    }
    // Keep unrelated original short-edge vertex tolerances unchanged.
    return largest;
}

int main(int argc, char** argv) {
    if (argc != 4) return 2;
    try {
        TopoDS_Shape shape;
        BRep_Builder builder;
        if (!BRepTools::Read(shape, argv[1], builder)) return 3;
        const double before = fitCurves(shape);
        std::ifstream input(argv[2]);
        std::vector<gp_Pnt> allowed;
        double x, y, z;
        while (input >> x >> y >> z) allowed.emplace_back(x, y, z);
        if (allowed.empty()) return 4;
        ShapeUpgrade_UnifySameDomain unify(shape, true, false, true);
        unify.SetSafeInputMode(true);
        unify.SetLinearTolerance(.001);
        unify.SetAngularTolerance(.003);
        for (TopExp_Explorer v(shape, TopAbs_VERTEX); v.More(); v.Next()) {
            auto vertex = TopoDS::Vertex(v.Current());
            const auto point = BRep_Tool::Pnt(vertex);
            bool inside = false;
            for (const auto& candidate : allowed)
                if (point.Distance(candidate) < 1e-7) { inside = true; break; }
            if (!inside) unify.KeepShape(vertex);
        }
        unify.Build();
        shape = unify.Shape();
        const double after = fitCurves(shape);
        if (!BRepCheck_Analyzer(shape).IsValid()) return 5;
        BRepTools::Write(shape, argv[3]);
        std::cout << "maximum_curve_fit_error_mm=" << std::max(before, after) << '\n';
        return 0;
    } catch (const Standard_Failure& error) {
        std::cerr << error.GetMessageString() << '\n';
        return 6;
    }
}
