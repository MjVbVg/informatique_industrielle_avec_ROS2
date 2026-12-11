"""La documentation du projet 5 barres dit vrai sur le code.

Relit les pages du projet et vérifie, dans le dépôt :
  * les commandes ``ros2 launch`` / ``ros2 run`` (fichier de lancement, exécutable, sous-commande) ;
  * les fichiers, topics, nœuds et noms de tests cités ;
  * les nombres de tests annoncés ;
  * les valeurs de la page « Dessiner » (vitesse, taille des lettres, zone) contre insa.yaml.
Les textes sont lus tels quels : aucun outil ROS n'est nécessaire.
"""

import glob
import os
import re

from doc_paths import PAGES, read, REPO, short, WS_SRC
import pytest
import yaml

DOC_TEXT = {short(p): read(p) for p in PAGES}
CODE_EXT = (".py", ".cpp", ".hpp", ".yaml", ".xacro", ".xml")


def code_files(tests=False):
    files = [f for f in glob.glob(os.path.join(WS_SRC, "**", "*"), recursive=True)
             if f.endswith(CODE_EXT) and "__pycache__" not in f]
    return [f for f in files if tests or f"{os.sep}test{os.sep}" not in f]


CODE = {f: read(f) for f in code_files()}


def find(pattern):
    """Renvoie [(page, ligne, groupes)] pour chaque occurrence de pattern dans les pages."""
    out = []
    for page, text in DOC_TEXT.items():
        for m in re.finditer(pattern, text):
            out.append((page, text.count("\n", 0, m.start()) + 1, m.groups()))
    return out


def executables(package):
    """Renvoie les exécutables qu'installe un paquet (C++, scripts, Python)."""
    names = set()
    cmake = os.path.join(WS_SRC, package, "CMakeLists.txt")
    if os.path.exists(cmake):
        text = read(cmake)
        names |= set(re.findall(r"add_executable\(\s*(\w+)", text))
        for block in re.findall(r"install\(\s*PROGRAMS([^)]*)\)", text):
            names |= {os.path.basename(p) for p in block.split() if "/" in p}
    setup = os.path.join(WS_SRC, package, "setup.py")
    if os.path.exists(setup):
        names |= set(re.findall(r"[\"'](\w+)\s*=\s*[\w.]+:\w+", read(setup)))
    return names


# ------------------------------------------------------------------- commandes
def test_doc_cites_commands():
    assert find(r"ros2 (launch|run) "), "aucune commande ros2 trouvée : le test ne vérifie rien"


@pytest.mark.parametrize("page,line,groups", find(r"ros2 launch (\w+) ([\w.]+\.launch\.py)"))
def test_launch_file_exists(page, line, groups):
    package, launch = groups
    path = os.path.join(WS_SRC, package, "launch", launch)
    assert os.path.exists(path), f"{page}:{line} : {package}/launch/{launch} n'existe pas"


@pytest.mark.parametrize("page,line,groups", find(r"ros2 run (\w+) ([\w.]+)(?: ([a-z]\w*))?"))
def test_run_executable_exists(page, line, groups):
    package, exe, sub = groups
    available = executables(package)
    assert exe in available, f"{page}:{line} : {package} n'installe pas {exe} (installe {sorted(available)})"
    if sub:
        script = glob.glob(os.path.join(WS_SRC, package, "**", exe), recursive=True)
        assert script and re.search(rf"add_parser\(\s*[\"']{sub}[\"']", read(script[0])), \
            f"{page}:{line} : {exe} n'a pas de sous-commande « {sub} »"


# --------------------------------------------------------------- noms cités
CITED_FILES = find(r"``([\w./-]+\.(?:py|cpp|hpp|yaml|xml|xacro|ini|rviz))``")


@pytest.mark.parametrize("page,line,groups", CITED_FILES)
def test_cited_file_exists(page, line, groups):
    path = groups[0]
    if path.startswith(("/tmp", "/ws/build")):
        pytest.skip("chemin temporaire d'un exemple")
    suffix = path.lstrip("/").removeprefix("ws/")
    matches = [f for f in glob.glob(os.path.join(REPO, "**", os.path.basename(path)), recursive=True)
               if f.replace(os.sep, "/").endswith("/" + suffix) and "/build/" not in f]
    assert matches, f"{page}:{line} : fichier ``{path}`` introuvable dans le dépôt"


TOPICS = find(r"``(/[a-z_][\w]*(?:/[\w]+)+|/[a-z_]+)``")


@pytest.mark.parametrize("page,line,groups", TOPICS)
def test_cited_topic_exists_in_code(page, line, groups):
    topic = groups[0]
    if topic.startswith(("/ws", "/tmp", "/opt", "/dev", "/home")):
        pytest.skip("chemin de fichier, pas un topic")
    node, _, rest = topic.lstrip("/").partition("/")
    found = any(f'"{topic}"' in t or f"'{topic}'" in t for t in CODE.values())
    # service ou topic privé d'un nœud : "~/reset" déclaré dans le nœud "five_bars_sim"
    found = found or any(f'"~/{rest}"' in t and f'"{node}"' in t for t in CODE.values())
    assert found, f"{page}:{line} : ``{topic}`` n'apparaît dans aucun fichier du code"


@pytest.mark.parametrize("page,line,groups", find(r"(?m)^- ``(\w+)`` :"))
def test_listed_node_exists(page, line, groups):
    node = groups[0]
    every = set().union(*(executables(p) for p in os.listdir(WS_SRC)))
    assert node in every, f"{page}:{line} : aucun paquet n'installe le nœud ``{node}``"


TEST_FILES = {f: read(f) for f in code_files(tests=True) if os.path.basename(f).startswith("test_")}


@pytest.mark.parametrize("page,line,groups", find(r"``(test_\w+)``"))
def test_cited_test_exists(page, line, groups):
    name = groups[0]
    assert any(re.search(rf"def {name}\(", t) for t in TEST_FILES.values()), \
        f"{page}:{line} : aucun test ``{name}`` dans les fichiers de test"


# ------------------------------------------------------------ nombres de tests
def count_tests(path):
    text = read(path)
    if path.endswith(".cpp"):
        return len(re.findall(r"^\s*TEST(?:_F)?\(", text, re.M))
    return len(re.findall(r"^\s*def test_\w+\(", text, re.M))


def test_announced_count_in_list_tables():
    """Les lignes de tableau « ``…/test_x.py`` … N tests » annoncent le bon nombre."""
    rows = find(r"\* - ``(\w+/test/(test_\w+\.py))``\s*\n\s*- [^\n]*\n\s*- (\d+) tests?")
    assert rows, "aucun tableau de tests trouvé"
    wrong = []
    for page, line, (path, _, announced) in rows:
        real = count_tests(os.path.join(WS_SRC, path))
        if real != int(announced):
            wrong.append(f"{page}:{line} : {path} annonce {announced} tests, il en contient {real}")
    assert wrong == [], "\n".join(wrong)


@pytest.mark.parametrize("page,line,groups", find(r"package ``(\w+)`` contient aussi (\d+) tests"))
def test_announced_package_test_count(page, line, groups):
    package, announced = groups
    files = glob.glob(os.path.join(WS_SRC, package, "test", "test_*.*"))
    real = sum(count_tests(f) for f in files if f.endswith((".py", ".cpp")))
    assert real == int(announced), \
        f"{page}:{line} : le paquet {package} contient {real} tests, pas {announced} " \
        f"({', '.join(f'{os.path.basename(f)} : {count_tests(f)}' for f in sorted(files))})"


# ------------------------------------------------- page « Dessiner » / insa.yaml
INSA = yaml.safe_load(read(os.path.join(WS_SRC, "five_bars_control", "config", "insa.yaml")))
INSA = INSA["writer"]["ros__parameters"]
DRAW_PAGE = next(p for p in DOC_TEXT if "dessin" in p)


def pen_down_strokes():
    """Renvoie les traits écrits (stylo baissé) d'insa.yaml : [((x0, y0), (x1, y1)), ...] en mm."""
    p = INSA["points"]
    pts = [(p[i], p[i + 1], p[i + 2] > 0.5) for i in range(0, len(p), 3)]
    # writer part de home ; un trait va du point précédent au point courant s'il est baissé
    pts = [(73.45, 202.2, False)] + pts
    return [(pts[k - 1][:2], pts[k][:2]) for k in range(1, len(pts)) if pts[k][2]]


def pen_down_points():
    return [pt for stroke in pen_down_strokes() for pt in stroke]


def letters():
    """Regroupe en lettres les traits dont les étendues en x se chevauchent."""
    groups = []
    for stroke in sorted(pen_down_strokes(), key=lambda s: min(s[0][0], s[1][0])):
        lo, hi = sorted((stroke[0][0], stroke[1][0]))
        if groups and lo <= groups[-1]["hi"] + 1e-9:
            groups[-1]["hi"] = max(groups[-1]["hi"], hi)
            groups[-1]["strokes"].append(stroke)
        else:
            groups.append({"lo": lo, "hi": hi, "strokes": [stroke]})
    return [g["strokes"] for g in groups]


def test_drawing_speed_matches_insa_yaml():
    speeds = re.findall(r"vitesse constante\s*\((\d+(?:[.,]\d+)?) mm/s\)", DOC_TEXT[DRAW_PAGE])
    assert speeds, "vitesse non trouvée dans la page"
    assert float(speeds[0].replace(",", ".")) == INSA["speed"], \
        f"la doc annonce {speeds[0]} mm/s, insa.yaml règle speed = {INSA['speed']} mm/s"


def test_letter_size_matches_insa_yaml():
    m = re.search(r"lettres font (\d+) × (\d+) mm", DOC_TEXT[DRAW_PAGE])
    assert m, "taille des lettres non trouvée dans la page"
    width, height = float(m.group(1)), float(m.group(2))
    sizes = []
    for strokes in letters():
        xs = [pt[0] for s in strokes for pt in s]
        ys = [pt[1] for s in strokes for pt in s]
        sizes.append((max(xs) - min(xs), max(ys) - min(ys)))
    assert len(sizes) == 4, f"{len(sizes)} lettres trouvées dans insa.yaml au lieu de 4 (INSA)"
    assert max(w for w, _ in sizes) == pytest.approx(width), \
        f"lettres de {sizes} mm (largeur, hauteur), la doc dit {width} × {height}"
    assert max(h for _, h in sizes) == pytest.approx(height), \
        f"lettres de {sizes} mm (largeur, hauteur), la doc dit {width} × {height}"


def test_writing_zone_matches_insa_yaml():
    m = re.search(r"x entre (\d+) et (\d+) mm, y entre (\d+) et (\d+) mm", DOC_TEXT[DRAW_PAGE])
    assert m, "zone d'écriture non trouvée dans la page"
    x0, x1, y0, y1 = map(float, m.groups())
    outside = [(x, y) for x, y in pen_down_points() if not (x0 <= x <= x1 and y0 <= y <= y1)]
    assert outside == [], f"points écrits hors de la zone annoncée : {outside}"
