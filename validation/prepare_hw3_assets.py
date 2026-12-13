"""Inspect official resources, replace FVM only, and stage unchanged SVD/data for CI."""
import copy
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import tarfile

root = Path.cwd()
original = root / 'HW3/house.unitypackage'
assert hashlib.sha256(original.read_bytes()).hexdigest() == '61cbb738685110fdbe03bc17dea1cd5baaa38223c9d4139c0f6c2736c3af3f14'
assert hashlib.sha256((root / 'HW3/lab3.pdf').read_bytes()).hexdigest() == 'f3f6ce7c5acf864e2073f1a924200b51fd68c3ce1ba7a03a4402a30e2224f18f'
out = root / 'HW3/results'
out.mkdir(parents=True, exist_ok=True)
assets = root / 'hw3-assets/Assets'
assets.mkdir(parents=True, exist_ok=True)
solution = (root / 'HW3/Scripts/FVM.cs').read_bytes()
replacements = {}
source_hashes = {}
with tarfile.open(original, 'r:gz') as archive:
    members = archive.getmembers()
    assert all(not PurePosixPath(m.name).is_absolute() and '..' not in PurePosixPath(m.name).parts
               and not m.issym() and not m.islnk() for m in members)
    files = {m.name: archive.extractfile(m).read() for m in members if m.isfile()}
    normalized = {PurePosixPath(name).as_posix(): name for name in files}
    for name, data in files.items():
        if not name.endswith('/pathname'):
            continue
        path = data.decode().strip()
        if path not in ['Assets/house2.node', 'Assets/house2.ele', 'Assets/SVD.cs', 'Assets/FVM.cs']:
            continue
        asset = normalized[PurePosixPath(name).parent.as_posix() + '/asset']
        if path in ['Assets/house2.node', 'Assets/house2.ele', 'Assets/SVD.cs']:
            (assets / PurePosixPath(path).name).write_bytes(files[asset])
            source_hashes[path] = hashlib.sha256(files[asset]).hexdigest()
        if path == 'Assets/FVM.cs':
            replacements[asset] = solution
            before, after = files[asset].decode('utf-8-sig'), solution.decode('utf-8-sig')
            # Keep original file parsing, coordinate transform and render mesh construction.
            old_prefix = before[before.index('void Start()'):before.index('//TODO: Need to allocate and assign inv_Dm')]
            new_prefix = after[after.index('void Start()'):after.index('inv_Dm = new Matrix4x4')]
            tokens = lambda s: re.sub(r'\s+', '', re.sub(r'//[^\n]*|/\*.*?\*/', '', s, flags=re.S))
            assert tokens(old_prefix) == tokens(new_prefix)
            for variable, value in [('dt', '0.003f'), ('mass', '1'), ('stiffness_0', '20000.0f'),
                                    ('stiffness_1', '5000.0f'), ('damp', '0.999f')]:
                assert re.search(r'float\s+' + variable + r'\s*=\s*' + re.escape(value) + r'\s*;', after)
    assert len(replacements) == 1 and len(source_hashes) == 3
    package = out / 'self-study-lab3.unitypackage'
    with tarfile.open(package, 'w:gz') as result:
        for member in members:
            updated = copy.copy(member)
            if member.isfile():
                content = replacements.get(member.name, files[member.name])
                updated.size = len(content)
                result.addfile(updated, io.BytesIO(content))
            else:
                result.addfile(updated)
with tarfile.open(package, 'r:gz') as check:
    updated_files = {m.name: check.extractfile(m).read() for m in check if m.isfile()}
assert files.keys() == updated_files.keys()
changed = [name for name in files if files[name] != updated_files[name]]
assert sorted(changed) == sorted(replacements)
summary = dict(original_package_url='https://community-1252524126.file.myqcloud.com/file/ecommunity-83572220.unitypackage',
               original_package_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),
               handout_sha256=hashlib.sha256((root / 'HW3/lab3.pdf').read_bytes()).hexdigest(),
               output_package_sha256=hashlib.sha256(package.read_bytes()).hexdigest(), output_package_bytes=package.stat().st_size,
               original_tar_members=len(members), changed_script_payloads=changed,
               every_other_asset_payload_unchanged=True, original_start_prefix_and_parameters_unchanged=True,
               original_svd_and_mesh_sha256=source_hashes, source_script_sha256=hashlib.sha256(solution).hexdigest(),
               unity_editor_import_verified=False, formal_submission=False)
(out / 'package-verification.json').write_text(json.dumps(summary, indent=2) + '\n')
print(json.dumps(summary, indent=2))
