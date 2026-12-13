"""Align C1_R1 to C4 after widening C1's native right rims to 2.1 mm."""
import base_bridge_wedge_trial as trial

PARAMETERS=dict(target='C1_R1',source_name='BaseC1RightRims',
    feature_name='BaseC1R1Wedge',reference='C4_R3',
    cache_name='Base-C1-R1-Wedge',report_name='base-c1-r1-wedge-report.json')


def rebuild_cache(root,doc):
    return trial.rebuild_cache(root,doc,through_stock=True,prismatic=True,**PARAMETERS)


def apply_cached(doc,root):
    return trial.apply_cached(doc,root,**PARAMETERS)
