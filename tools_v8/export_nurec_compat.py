"""Preserve SH0 radiance while padding the legacy Isaac 5.1 NuRec layout.

No positions, scales, opacity, rotations or DC colors are changed. Higher
spherical harmonic coefficients are exactly zero, so no visual detail is invented.
Run with the existing NVIDIA 3DGRUT exporter environment.
"""
import argparse,json,sys
from dataclasses import replace
from pathlib import Path
import numpy as np


def pad_sh_coefficients(specular, source_degree, target_degree):
    coefficients=np.asarray(specular)
    if target_degree<source_degree or not 0<=source_degree<=target_degree<=3:
        raise ValueError('invalid SH degree or would discard source coefficients')
    expected=3*((source_degree+1)**2-1)
    if coefficients.ndim!=2 or coefficients.shape[1]!=expected:
        raise ValueError('source SH layout does not match its degree')
    result=np.zeros((len(coefficients),3*((target_degree+1)**2-1)),dtype=coefficients.dtype)
    result[:,:expected]=coefficients
    return result


def export(source, output, degree=3):
    sys.path.insert(0,'/home/dataset-assist-0/tools/3dgrut')
    from threedgrut.export.importers import PLYImporter
    from threedgrut.export.adapter import AttributesExportAdapter
    from threedgrut.export.usd.nurec.exporter import NuRecExporter
    attrs,caps=PLYImporter().load(Path(source))
    original_degree=caps.sh_degree
    if degree<original_degree:raise ValueError('would discard source SH coefficients')
    if degree!=original_degree:
        specular=pad_sh_coefficients(attrs.specular,original_degree,degree)
        attrs=replace(attrs,specular=specular);caps=replace(caps,sh_degree=degree)
    out=Path(output);out.parent.mkdir(parents=True,exist_ok=True)
    if out.exists():raise FileExistsError(out)
    NuRecExporter(export_cameras=False,export_post_processing=False).export(AttributesExportAdapter(attrs,caps,is_preactivation=True),out,
                          apply_coordinate_transform=False,validate_usd=False)
    report={'source':str(source),'asset':str(out),'gaussians':caps.num_gaussians,
            'source_sh_degree':original_degree,'storage_sh_degree':degree,
            'added_sh_coefficients':'exact zeros','original_gaussian_parameters_preserved':True}
    out.with_suffix('.export.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--output',required=True)
    p.add_argument('--degree',type=int,default=3);a=p.parse_args();export(a.source,a.output,a.degree)
