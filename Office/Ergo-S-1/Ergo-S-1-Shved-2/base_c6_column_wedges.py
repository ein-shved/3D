"""Bottom-anchored C6 wedges after rebuilding its right rims to 3 mm."""
import base_c3_column_wedges as shared


def rebuild_cache(root, doc):
    return shared.rebuild_column(
        root, doc, column=6, source_name='BaseC6RightRims',
        previous_report_name='base-c5-column-wedges-report.json',
        rows=range(1, 5), rim_width=3.0)


def apply_cached(doc, root):
    return shared.apply_cached(doc, root, column=6)
