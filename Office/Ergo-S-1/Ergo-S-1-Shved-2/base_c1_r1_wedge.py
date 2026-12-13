"""One additional wedge on C1_R1; the original C3_R1 trial stays intact."""
import base_bridge_wedge_trial as trial

PARAMETERS = dict(target='C1_R1',source_name='BaseBridgeWedgeTrial',
    feature_name='BaseC1R1Wedge',reference='C4_R3',
    cache_name='Base-C1-R1-Wedge',report_name='base-c1-r1-wedge-report.json')


def rebuild_cache(root,doc):
    return trial.rebuild_cache(root,doc,**PARAMETERS)


def apply_cached(doc,root):
    report=trial.apply_cached(doc,root,**PARAMETERS)
    if doc.getObject('BaseC1R1Wedge45') is not None:
        from base_c1_r1_wedge_45 import apply_cached as apply_45
        apply_45(doc,root)
    return report
