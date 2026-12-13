"""Inspect the original package and replace only its two script payloads."""
import copy
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import tarfile

root=Path.cwd()
original=next((root/'HW1').glob('*.unitypackage'))
out=root/'HW1/results';out.mkdir(parents=True,exist_ok=True)
assets=root/'hw1-assets';assets.mkdir(exist_ok=True)
replacements={}
with tarfile.open(original,'r:gz') as archive:
    members=archive.getmembers()
    assert all(not PurePosixPath(member.name).is_absolute() and '..' not in PurePosixPath(member.name).parts
               and not member.issym() and not member.islnk() for member in members)
    paths={}
    normalized_members={PurePosixPath(member.name).as_posix():member for member in members}
    for member in members:
        if member.name.endswith('/pathname'):
            paths[PurePosixPath(member.name).parent.as_posix()]=archive.extractfile(member).read().decode().strip()
    for folder,name in paths.items():
        if name.endswith('.cs'):
            solution=root/'HW1/Scripts'/PurePosixPath(name).name
            assert solution.is_file()
            replacements[normalized_members[folder+'/asset'].name]=solution.read_bytes()
        if name=='Assets/bunny.obj':
            original_mesh=archive.extractfile(normalized_members[folder+'/asset']).read()
            (assets/'bunny.obj').write_bytes(original_mesh)
    package=out/'self-study-lab1.unitypackage'
    with tarfile.open(package,'w:gz') as result:
        for member in members:
            if member.isfile():
                content=replacements.get(member.name,archive.extractfile(member).read())
                updated=copy.copy(member);updated.size=len(content)
                result.addfile(updated,io.BytesIO(content))
            else:
                result.addfile(copy.copy(member))
with tarfile.open(original,'r:gz') as before,tarfile.open(package,'r:gz') as after:
    original_files={member.name:before.extractfile(member).read() for member in before if member.isfile()}
    updated_files={member.name:after.extractfile(member).read() for member in after if member.isfile()}
    assert original_files.keys()==updated_files.keys()
    changed=[name for name in original_files if original_files[name]!=updated_files[name]]
    assert sorted(changed)==sorted(replacements) and len(changed)==2
    original_shape=next(content.decode('utf-8-sig') for name,content in original_files.items()
                        if name.endswith('/asset') and b'Matrix4x4 Get_Rotation' in content)
    solution_shape=(root/'HW1/Scripts/Rigid_Bunny_by_Shape_Matching.cs').read_text()
    def polar_tokens(source):
        start=source.index('Matrix4x4 Get_Rotation(')
        opening=source.index('{',start);depth=1;closing=opening+1
        while depth:
            depth+=(source[closing]=='{')-(source[closing]=='}');closing+=1
        body=re.sub(r'//[^\n]*','',source[opening:closing])
        return re.sub(r'\s+','',body)
    assert polar_tokens(original_shape)==polar_tokens(solution_shape),'Provided polar-decomposition algorithm changed'
    summary=dict(original_package_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),
                 handout_sha256=hashlib.sha256((root/'HW1/lab1.pdf').read_bytes()).hexdigest(),
                 output_package_sha256=hashlib.sha256(package.read_bytes()).hexdigest(),output_package_bytes=package.stat().st_size,
                 original_tar_members=len(members),changed_script_payloads=changed,
                 every_other_asset_payload_unchanged=True,provided_polar_decomposition_unchanged=True,
                 original_obj_sha256=hashlib.sha256(original_mesh).hexdigest(),
                 original_obj_vertices=sum(line.startswith(b'v ') for line in original_mesh.splitlines()),
                 source_script_sha256={name:hashlib.sha256(content).hexdigest() for name,content in replacements.items()},
                 unity_editor_import_verified=False,formal_submission=False)
(out/'package-verification.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
