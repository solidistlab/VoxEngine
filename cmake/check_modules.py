"""Check header ownership and module dependencies."""
from pathlib import Path
import json, re, sys

STANDARD = set('algorithm any array atomic bitset cassert cctype cerrno cfenv cfloat charconv chrono cinttypes climits clocale cmath codecvt complex condition_variable csetjmp csignal cstdarg cstddef cstdint cstdio cstdlib cstring ctime cuchar cwchar cwctype deque exception execution filesystem forward_list fstream functional future initializer_list iomanip ios iosfwd iostream istream iterator limits list locale map memory memory_resource mutex new numeric optional ostream queue random ratio regex scoped_allocator set shared_mutex sstream stack stdexcept streambuf string string_view strstream system_error thread tuple type_traits typeindex typeinfo unordered_map unordered_set utility valarray variant vector'.split())
INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^>"\n]+)[>"]', re.M)

def check(root):
    root = Path(root).resolve()
    base = root / 'include/voxengine'
    spec = json.loads((root/'cmake/Modules.json').read_text())
    canonical = set(spec['canonical'])
    actual = {p.relative_to(base).as_posix() for p in base.rglob('*.h')}
    if actual != canonical:
        raise ValueError('header catalog differs: '+str(sorted(actual ^ canonical)))
    def owner(name):
        return name.rsplit('/',1)[0]
    modules = spec['modules']
    for name in canonical:
        if owner(name) not in modules: raise ValueError('unclassified header: '+name)
    def visit(module, active, done):
        if module in active: raise ValueError('module dependency cycle: '+module)
        if module in done: return
        if module not in modules: raise ValueError('unknown module: '+module)
        active.add(module)
        for other in modules[module]['dependencies']: visit(other,active,done)
        active.remove(module);done.add(module)
    done=set()
    for module in modules: visit(module,set(),done)
    for name in sorted(canonical):
        p=base/name; text=p.read_text(); includes=INCLUDE.findall(text)
        remainder=INCLUDE.sub('',text)
        remainder=re.sub(r'//[^\n]*|/\*.*?\*/','',remainder,flags=re.S)
        if re.sub(r'\s+','',remainder) in {'', '#pragmaonce'}:
            raise ValueError('canonical header has no implementation: '+name)
        for inc in includes:
            if inc in STANDARD: continue
            if inc=='intrin.h' and name=='core/bitmap_runs.h' and '#ifdef _MSC_VER' in text: continue
            target=(base.parent/inc).resolve() if inc.startswith('voxengine/') else (p.parent/inc).resolve()
            if not target.is_relative_to(base) or not target.is_file():
                raise ValueError('external dependency: '+name+' -> '+inc)
            dest=target.relative_to(base).as_posix()
            if dest not in canonical:
                raise ValueError('unlisted dependency: '+name+' -> '+dest)
            source_module=owner(name);dest_module=owner(dest)
            if dest_module != source_module and dest_module not in modules[source_module]['dependencies']:
                raise ValueError('forbidden module dependency: '+name+' -> '+dest)
    return {'canonical_headers':len(canonical),'modules':len(modules)}

if __name__=='__main__':
    try: print(json.dumps(check(sys.argv[1])))
    except ValueError as error: print(error,file=sys.stderr);sys.exit(1)
