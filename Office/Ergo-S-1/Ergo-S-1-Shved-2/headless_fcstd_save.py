"""Save geometry headlessly while retaining the existing FreeCAD GUI state."""
import os
import struct
import tempfile
import xml.etree.ElementTree as ET
import zipfile


def save_preserving_gui(doc,path,headless_copy):
    with zipfile.ZipFile(path) as old:
        names=set(old.namelist())
        gui=ET.fromstring(old.read('GuiDocument.xml'))
        referenced={v for element in gui.iter() for v in element.attrib.values() if v in names}
        assets={name:old.read(name) for name in referenced}
        providers={v.get('name'):v for v in gui.iter('ViewProvider')}
        def property_element(name,prop):
            return next(p for p in providers[name].iter('Property') if p.get('name')==prop)
        property_element('WristRestFittedUpperSurface','Visibility').find('Bool').set('value','false')
        for name in ['WristSidePlanarContinuation','WristSideClosingEdge']:
            if name in providers and doc.getObject(name) and not doc.getObject(name).Visibility:
                property_element(name,'Visibility').find('Bool').set('value','false')
        target=property_element('WristUpperClosedToRed','ShapeAppearance').find('MaterialList')
        main=property_element('WristRestFittedUpperSurface','ShapeAppearance').find('MaterialList')
        a,b=assets[target.get('file')],assets[main.get('file')]
        na,nb=struct.unpack('<I',a[:4])[0],struct.unpack('<I',b[:4])[0]
        assert na>=2 and nb>=1 and target.get('version')=='3'
        assert not any(a[4+24*na:]) and not any(b[4+24*nb:])
        face_count=len(doc.WristUpperClosedToRed.Shape.Faces)
        assert face_count in [2,3]
        records=(a[4:4+24] if face_count==2 else a[4:4+48])+b[4:4+24]
        materials=struct.pack('<I',face_count)+records+bytes(12*face_count)
        target.set('file','ShapeAppearanceWristHealed')
        assets['ShapeAppearanceWristHealed']=materials
        gui_data=ET.tostring(gui,encoding='utf-8',xml_declaration=True)
    # saveCopy keeps the original document filename and relative references.
    doc.saveCopy(str(headless_copy))
    fd,temporary=tempfile.mkstemp(prefix='.wrist-save-',suffix='.FCStd',dir=str(path.parent))
    os.close(fd)
    try:
        with zipfile.ZipFile(headless_copy) as native,zipfile.ZipFile(temporary,'w',zipfile.ZIP_DEFLATED) as out:
            for name in native.namelist():
                if name!='GuiDocument.xml' and name not in assets:
                    out.writestr(name,native.read(name))
            for name,data in assets.items():
                out.writestr(name,data)
            out.writestr('GuiDocument.xml',gui_data)
        with zipfile.ZipFile(temporary) as check:
            assert check.testzip() is None
            assert struct.unpack('<I',check.read('ShapeAppearanceWristHealed')[:4])[0]==face_count
            for name,data in assets.items():
                assert check.read(name)==data
        os.replace(temporary,path)
    finally:
        if os.path.exists(temporary):os.unlink(temporary)
    return dict(gui_assets_preserved=len(assets),healed_face_materials=face_count,
                original_main_hidden=True)
