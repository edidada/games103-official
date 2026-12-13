"""Package the HW4 solution while preserving the official scene and drag scripts."""
import copy
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import tarfile

root = Path.cwd()
original = root / 'HW4/wave.unitypackage'
handout = root / 'HW4/lab4.pdf'
sha = lambda data: hashlib.sha256(data).hexdigest()
assert sha(original.read_bytes()) == '7612a0f9ffed0c0ef582754bdb2651f7496cc72f1becf8a6b4e6ab5de02e6f73'
assert sha(handout.read_bytes()) == 'fe7e8f510e3aab9f694a216b0985b93dbb9a4078a2b2c13cb5a0713f46b6f185'
out = root / 'HW4/results'
out.mkdir(parents=True, exist_ok=True)
assets = root / 'hw4-assets/Assets'
assets.mkdir(parents=True, exist_ok=True)
solution = (root / 'HW4/Scripts/wave_motion.cs').read_bytes()
tokens = lambda s: re.sub(r'\s+', '', re.sub(r'//[^\n]*|/\*.*?\*/', '', s, flags=re.S))


def method(source, name):
    start = re.search(r'\b(?:void|float)\s+' + name + r'\s*\(', source).start()
    body = source.index('{', start)
    depth = 1
    end = body + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


with tarfile.open(original, 'r:gz') as archive:
    members = archive.getmembers()
    assert all(not PurePosixPath(m.name).is_absolute() and '..' not in PurePosixPath(m.name).parts
               and not m.issym() and not m.islnk() for m in members)
    files = {m.name: archive.extractfile(m).read() for m in members if m.isfile()}
normalized = {PurePosixPath(name).as_posix(): name for name in files}
paths = {data.decode().strip(): normalized.get(str(PurePosixPath(name).parent / 'asset'))
         for name, data in files.items() if name.endswith('/pathname')}
source = files[paths['Assets/wave_motion.cs']].decode('utf-8-sig')
after = solution.decode('utf-8-sig')
for name in ['A_Times', 'Dot', 'Conjugate_Gradient']:
    assert tokens(method(source, name)) == tokens(method(after, name)), name
original_start = method(source, 'Start')[:-1]
assert tokens(method(after, 'Start')).startswith(tokens(original_start))
for kind, name, value in [('int', 'size', '100'), ('float', 'rate', '0.005f'),
                          ('float', 'gamma', '0.004f'), ('float', 'damping', '0.996f')]:
    assert re.search(kind + r'\s+' + name + r'\s*=\s*' + re.escape(value) + r'\s*;', after)
assert 'for(intl=0;l<8;l++){Shallow_Wave(old_h,h,new_h);}' in tokens(method(after, 'Update'))
hashes = {}
for path in ['Assets/cube_motion.cs', 'Assets/block_motion.cs']:
    data = files[paths[path]]
    (assets / PurePosixPath(path).name).write_bytes(data)
    hashes[path] = sha(data)

# Read the original scene, rather than silently constructing a different fixture.
scene = files[paths['Assets/Scenes/SampleScene.unity']].decode('utf-8-sig')
records = {}
for match in re.finditer(r'^--- !u!(\d+) &(\d+)\n(.*?)(?=^--- !u!|\Z)', scene, re.M | re.S):
    records[match[2]] = (int(match[1]), match[3])
objects = {}
for identifier, (kind, text) in records.items():
    if kind != 1:
        continue
    name = re.search(r'^  m_Name: (.+)$', text, re.M)[1]
    if name not in ['Cube', 'Block', 'Plane']:
        continue
    components = [records[m] for m in re.findall(r'component: \{fileID: (\d+)\}', text)]
    transform = next(body for tag, body in components if tag == 4)

    def vector(field, axes):
        raw = re.search(r'^  ' + field + r': \{([^}]+)\}', transform, re.M)[1]
        values = dict(re.findall(r'(\w+): ([^,}]+)', raw))
        return [float(values[axis]) for axis in axes]

    item = dict(position=vector('m_LocalPosition', 'xyz'), rotation=vector('m_LocalRotation', 'xyzw'),
                scale=vector('m_LocalScale', 'xyz'))
    assert item['rotation'] == [0, 0, 0, 1] and item['scale'] == [1, 1, 1]
    if name != 'Plane':
        collider = next(body for tag, body in components if tag == 65)
        assert 'm_Size: {x: 1, y: 1, z: 1}' in collider
        assert 'm_Center: {x: 0, y: 0, z: 0}' in collider
        assert 'm_Enabled: 1' in collider
        item['box_size'] = [1, 1, 1]
        item['box_center'] = [0, 0, 0]
    objects[name] = item
assert set(objects) == {'Cube', 'Block', 'Plane'}
assert objects['Plane']['position'] == [0, 0, 0], objects
(out / 'original-scene.json').write_text(json.dumps(objects, indent=2) + '\n')

replacements = {paths['Assets/wave_motion.cs']: solution}
package = out / 'self-study-lab4.unitypackage'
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
assert changed == list(replacements)
summary = dict(original_package_sha256=sha(original.read_bytes()), handout_sha256=sha(handout.read_bytes()),
               output_package_sha256=sha(package.read_bytes()), output_package_bytes=package.stat().st_size,
               original_tar_members=len(members), changed_script_payloads=changed,
               every_other_asset_payload_unchanged=True, original_cg_methods_unchanged=True,
               original_start_prefix_parameters_and_eight_substeps_unchanged=True,
               original_drag_scripts_sha256=hashes, source_script_sha256=sha(solution),
               original_scene=objects, unity_editor_import_verified=False, formal_submission=False)
(out / 'package-verification.json').write_text(json.dumps(summary, indent=2) + '\n')
print(json.dumps(summary, indent=2))
