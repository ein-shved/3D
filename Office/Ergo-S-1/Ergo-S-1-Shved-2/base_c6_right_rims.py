"""Rebuild the whole C6 outer wall and neighbouring faces with 3-mm rims."""
import base_c1_right_rims as shared

PARAMETERS = dict(cache_name='Base-C6-Right-Rims',feature_name='BaseC6RightRims',
                  report_name='base-c6-right-rims-report.json')


def rebuild_cache(root, doc):
    return shared.rebuild_cache(root, doc, config_name='base-c6-right-rims.json',
                                **PARAMETERS)


def apply_cached(doc, root):
    return shared.apply_cached(doc, root, cascade=False, **PARAMETERS)
