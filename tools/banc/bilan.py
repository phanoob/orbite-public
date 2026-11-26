"""bilan.py <dossier avant> <dossier après> [numéros] : verdict, temps, faces et écart de chaque modèle,
pour deux dossiers écrits par rejeu.sh."""
import os, re, sys, subprocess

S = os.path.dirname(os.path.abspath(__file__))


def info(d, i):
    log = os.path.join(d, f'{i:02d}.log')
    if not os.path.exists(log):
        return None
    t = open(log, encoding='utf-8', errors='replace').read()
    verdict = 'Prêt' if 'Prêt à imprimer.' in t else ('Non récupéré' if 'Non récupéré' in t else ('Impossible' if 'Réparation impossible' in t else '?'))
    m = re.search(r'Réparation en (\d+) ms', t)
    ms = int(m.group(1)) if m else None
    m = re.search(r'^Forme : (.*)$', t, re.M)
    forme = m.group(1).replace('écart de forme ', '') if m else ''
    stl = os.path.join(d, f'{i:02d}.stl')
    faces = (os.path.getsize(stl) - 84) // 50 if os.path.exists(stl) else None
    m = re.search(r'Réparation en \d+ ms : (.*)$', t, re.M)
    steps = m.group(1) if m else ''
    return dict(verdict=verdict, ms=ms, forme=forme, faces=faces, steps=steps, stl=stl)


def compare(a, b, names, only):
    for i, name in enumerate(names, 1):
        if only and i not in only:
            continue
        x, y = info(a, i), info(b, i)
        if not x or not y:
            continue
        ta = f"{x['ms']/1000:.1f}" if x['ms'] else '-'
        tb = f"{y['ms']/1000:.1f}" if y['ms'] else '-'
        cmp = ''
        if x['faces'] and y['faces']:
            cmp = subprocess.run([sys.executable, os.path.join(S, 'ecart.py'), x['stl'], y['stl']], capture_output=True, text=True, encoding='utf-8', env={**os.environ, 'PYTHONIOENCODING': 'utf-8'}).stdout.strip()
        flag = '' if x['verdict'] == y['verdict'] else '  <-- VERDICT CHANGÉ'
        print(f"{i:02d} {name[:34]:34} | {x['verdict']} -> {y['verdict']}{flag} | {ta} s -> {tb} s | forme {x['forme']} -> {y['forme']}")
        print(f"   {cmp}")
        if x['steps'] != y['steps']:
            print(f"   avant : {x['steps'][:300]}\n   après : {y['steps'][:300]}")


def main():
    a, b = sys.argv[1], sys.argv[2]
    only = [int(x) for x in sys.argv[3:]]
    for name in ('modeles', 'hasard', 'boites'):
        path = os.path.join(S, name + '.txt')
        if not os.path.exists(path):
            continue
        names = [os.path.basename(l.strip()) for l in open(path, encoding='utf-8')
                 if l.strip() and not l.lstrip().startswith('#')]
        print(f"== {name}")
        compare(os.path.join(a, name), os.path.join(b, name), names, only)


main()
