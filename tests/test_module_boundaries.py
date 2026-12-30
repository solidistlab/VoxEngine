import importlib.util, json, shutil, sys, tempfile
from pathlib import Path

root=Path(sys.argv[1]).resolve()
spec=importlib.util.spec_from_file_location('modules',root/'cmake/check_modules.py')
checker=importlib.util.module_from_spec(spec);spec.loader.exec_module(checker)
with tempfile.TemporaryDirectory(prefix='voxengine-modules-') as directory:
    scratch=Path(directory).resolve()
    assert scratch.is_relative_to(Path(tempfile.gettempdir()).resolve())
    shutil.copytree(root/'include',scratch/'include')
    (scratch/'cmake').mkdir()
    shutil.copy2(root/'cmake/Modules.json',scratch/'cmake/Modules.json')
    checker.check(scratch)
    cases=[
      ('core/storage.h','voxengine/tree/data/nary_tree.h'),
      ('field/base/view.h','voxengine/field/adapt/tree.h'),
      ('math/rk2.h','voxengine/solver/pcg.h'),
      ('geom/ray_box.h','Eigen/Dense'),
    ]
    base=scratch/'include/voxengine'
    for name,dependency in cases:
        p=base/name
        original=p.read_bytes()
        p.write_bytes(original+f'\n#include <{dependency}>\n'.encode())
        try: checker.check(scratch)
        except ValueError as error:
            assert name in str(error),str(error)
        else: raise RuntimeError('invalid dependency accepted: '+name)
        finally: p.write_bytes(original)

    # Reject include-only headers.
    p=base/'math/gradient.h'
    original=p.read_bytes()
    for targets in [('eno2.h',), ('eno2.h','rk2.h')]:
        includes=''.join(f'#include "voxengine/math/{name}"\n' for name in targets)
        p.write_bytes(('#pragma once\n// Only includes\n'+includes).encode())
        try: checker.check(scratch)
        except ValueError as error:
            assert 'canonical header has no implementation' in str(error),str(error)
        else: raise RuntimeError('include-only header accepted')
        finally: p.write_bytes(original)

    catalog_path=scratch/'cmake/Modules.json'
    original=catalog_path.read_bytes()
    catalog=json.loads(original)
    catalog['canonical'].remove('math/gradient.h')
    catalog_path.write_text(json.dumps(catalog))
    try: checker.check(scratch)
    except ValueError as error:
        assert 'header catalog differs' in str(error),str(error)
    else: raise RuntimeError('unlisted header accepted')
    finally: catalog_path.write_bytes(original)
    checker.check(scratch)
print('7 invalid module fixtures rejected; valid catalog accepted')
