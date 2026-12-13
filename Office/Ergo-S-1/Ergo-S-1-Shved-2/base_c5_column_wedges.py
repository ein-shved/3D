"""Bottom-anchored prismatic wedges for all C5 sockets, without wider rims."""
import base_c3_column_wedges as shared


def rebuild_cache(root, doc):
    return shared.rebuild_column(
        root, doc, column=5, source_name='BaseC3R5Wedge',
        previous_report_name='base-c3-column-wedges-report.json', rows=range(1, 6))


def apply_cached(doc, root):
    return shared.apply_cached(doc, root, column=5)
