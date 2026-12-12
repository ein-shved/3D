// Sew the approved wrist faces using the same OCCT version as FreeCAD.
// Curve/surface tolerances are measured after sewing; supports stay intact.
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib.hxx>
#include <BRepLib_CheckCurveOnSurface.hxx>
#include <BRep_Tool.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_Solid.hxx>
#include <TopoDS.hxx>
#include <TopExp_Explorer.hxx>
#include <iostream>
#include <algorithm>

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    try {
        const double sewingTolerance = .01;
        TopoDS_Shape input;
        BRep_Builder builder;
        if (!BRepTools::Read(input, argv[1], builder)) return 3;
        BRepBuilderAPI_Sewing sewing(sewingTolerance, true, true, true, false);
        sewing.SetMinTolerance(1e-7);
        sewing.SetMaxTolerance(sewingTolerance);
        sewing.SetLocalTolerancesMode(false);
        sewing.Add(input);
        sewing.Perform();
        std::cout << "free_edges=" << sewing.NbFreeEdges()
                  << " multiple_edges=" << sewing.NbMultipleEdges() << '\n';
        if (sewing.NbFreeEdges() || sewing.NbMultipleEdges()) return 4;

        ShapeFix_Shape fix(sewing.SewedShape());
        fix.SetPrecision(1e-6);
        fix.SetMinTolerance(1e-7);
        fix.SetMaxTolerance(sewingTolerance);
        fix.Perform();
        TopoDS_Shape shape = fix.Shape();
        BRepLib::SameParameter(shape, 1e-6, true);
        TopExp_Explorer shells(shape, TopAbs_SHELL);
        if (!shells.More()) return 5;
        TopoDS_Shell shell = TopoDS::Shell(shells.Current());
        shells.Next();
        if (shells.More()) return 6;
        BRepBuilderAPI_MakeSolid makeSolid(shell);
        TopoDS_Solid solid = makeSolid.Solid();
        BRepLib::OrientClosedSolid(solid);
        ShapeFix_Solid fixSolid(solid);
        fixSolid.SetPrecision(1e-6);
        fixSolid.SetMinTolerance(1e-7);
        fixSolid.SetMaxTolerance(sewingTolerance);
        fixSolid.Perform();
        shape = fixSolid.Solid();
        BRepLib::SameParameter(shape, 1e-6, true);

        double maximumError = 0;
        for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
            const TopoDS_Face face = TopoDS::Face(f.Current());
            for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(e.Current());
                if (BRep_Tool::Degenerated(edge)) continue;
                BRepLib_CheckCurveOnSurface check(edge, face);
                check.Perform();
                if (!check.IsDone()) return 7;
                const double error = check.MaxDistance();
                maximumError = std::max(maximumError, error);
                // The original lower support already uses a 0.025 mm
                // boundary fit. Reject an unexpected increase beyond it.
                if (error > .025) return 8;
                if (error + 1e-7 > BRep_Tool::Tolerance(edge))
                    builder.UpdateEdge(edge, error * 1.001 + 1e-7);
            }
        }
        BRepLib::UpdateTolerances(shape, true);
        if (!BRepCheck_Analyzer(shape).IsValid()) return 9;
        std::cout << "maximum_curve_fit_error_mm=" << maximumError << '\n';
        BRepTools::Write(shape, argv[2]);
        return 0;
    } catch (const Standard_Failure& error) {
        std::cerr << error.GetMessageString() << '\n';
        return 10;
    }
}
