"""Preserve official HW2 assets, replacing exactly the two exercise scripts."""
import copy
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import tarfile

root = Path.cwd()
original = root / 'HW2/cloth.unitypackage'
assert hashlib.sha256(original.read_bytes()).hexdigest() == 'c9067d1a87eaf55a1022ab3bfcba697a5ae11e8ea5bc9de51d15865f703a53f7'
assert hashlib.sha256((root / 'HW2/lab2.pdf').read_bytes()).hexdigest() == '5eb4f58ac68d7ef1368cf2df324f9769391afeac815486db521886e34a61032d'
out = root / 'HW2/results'
out.mkdir(parents=True, exist_ok=True)
solutions = {name: (root / 'HW2/Scripts' / name).read_bytes() for name in ['implicit_model.cs', 'PBD_model.cs']}
replacements = {}

def method_tokens(source, name):
    start = re.search(r'\b(?:void|int)\s+' + re.escape(name) + r'\s*\(', source).start()
    opening = source.index('{', start)
    closing, depth = opening + 1, 1
    while depth:
        depth += (source[closing] == '{') - (source[closing] == '}')
        closing += 1
    return re.sub(r'\s+', '', re.sub(r'//[^\n]*', '', source[opening:closing]))

with tarfile.open(original, 'r:gz') as archive:
    members = archive.getmembers()
    assert all(not PurePosixPath(m.name).is_absolute() and '..' not in PurePosixPath(m.name).parts
               and not m.issym() and not m.islnk() for m in members)
    files = {m.name: archive.extractfile(m).read() for m in members if m.isfile()}
    normalized = {PurePosixPath(name).as_posix(): name for name in files}
    for name, data in files.items():
        if name.endswith('/pathname') and PurePosixPath(data.decode().strip()).name in solutions:
            basename = PurePosixPath(data.decode().strip()).name
            asset = normalized[PurePosixPath(name).parent.as_posix() + '/asset']
            replacements[asset] = solutions[basename]
            before = files[asset].decode('utf-8-sig')
            after = solutions[basename].decode('utf-8-sig')
            for method in ['Start', 'Quick_Sort', 'Quick_Sort_Partition', 'Swap']:
                assert method_tokens(before, method) == method_tokens(after, method), (basename, method)
    assert len(replacements) == 2
    package = out / 'self-study-lab2.unitypackage'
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
summary = dict(original_package_url='https://community-1252524126.file.myqcloud.com/file/ecommunity-50569124.unitypackage',
               original_package_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),
               handout_sha256=hashlib.sha256((root / 'HW2/lab2.pdf').read_bytes()).hexdigest(),
               output_package_sha256=hashlib.sha256(package.read_bytes()).hexdigest(), output_package_bytes=package.stat().st_size,
               original_tar_members=len(members), changed_script_payloads=changed,
               every_other_asset_payload_unchanged=True, original_start_and_edge_sort_methods_unchanged=True,
               source_script_sha256={name: hashlib.sha256(data).hexdigest() for name, data in solutions.items()},
               unity_editor_import_verified=False, formal_submission=False)
(out / 'package-verification.json').write_text(json.dumps(summary, indent=2) + '\n')
print(json.dumps(summary, indent=2))
