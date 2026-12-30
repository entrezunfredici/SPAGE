"""Génère data.rs à partir de l'AIEA (LiveChart, ENSDF) et du NIST.

Usage, depuis la racine du dépôt (le cache évite de retélécharger) :

    python -I crates/physics-radioactivity/tools/gen.py <dossier de cache> \
        crates/physics-radioactivity/src/data.rs \
        crates/physics-radioactivity/src/coefficients.rs
"""
import csv, html, io, os, re, sys, time, urllib.parse, urllib.request

CACHE, DATA, COEF = sys.argv[1], sys.argv[2], sys.argv[3]
IAEA = "https://nds.iaea.org/relnsd/v1/data"
NIST = "https://physics.nist.gov"


def fetch(name, url, form=None):
    path = os.path.join(CACHE, name)
    if not os.path.exists(path):
        body = urllib.parse.urlencode(form).encode() if form else None
        request = urllib.request.Request(url, body, {"User-Agent": "Mozilla/5.0"})
        for attempt in range(4):
            try:
                with urllib.request.urlopen(request, timeout=60) as answer:
                    content = answer.read()
                break
            except OSError:
                if attempt == 3:
                    raise
                time.sleep(3)
        with open(path, "wb") as file:
            file.write(content)
    with open(path, encoding="utf-8", errors="replace") as file:
        return file.read()


def table(text):
    return list(csv.DictReader(io.StringIO(text)))


def number(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


states = table(fetch("gs.csv", f"{IAEA}?fields=ground_states&nuclides=all"))
ground = {(int(r["z"]), int(r["n"])): r for r in states}
SYMBOL = {int(r["z"]): r["symbol"] for r in states}
Z = {s: z for z, s in SYMBOL.items()}

ROOTS = ["K-40", "Co-60", "Sr-90", "Tc-99", "Cs-137", "Pm-147", "Po-210", "Ra-226",
         "Ac-227", "Th-232", "Pa-231", "U-234", "U-235", "U-238", "Np-237", "Pu-239",
         "Am-241", "Cm-244", "Bk-249", "Cf-252", "Es-253",
         # Produits d'activation par les neutrons lents.
         "Na-24", "Al-28", "Mn-56", "Au-198"]
# Sous ce pourcentage, une branche est abandonnée et les autres renormalisées.
SMALL = 0.1
STEP = {"A": (-2, -2), "B-": (1, -1), "EC": (-1, 1), "EC+B+": (-1, 1), "B+": (-1, 1)}


def key(name):
    symbol, mass = name.rstrip("m").split("-")
    z = Z[symbol]
    return z, int(mass) - z


def rows(name, kind):
    symbol, mass = name.rstrip("m").split("-")
    nuclide = f"{mass}{symbol.lower()}"
    text = fetch(f"{nuclide}_{kind}.csv",
                 f"{IAEA}?fields=decay_rads&nuclides={nuclide}&rad_types={kind}")
    if not text.startswith(("energy", "mean_energy")):
        return []
    found = table(text)
    isomer = name.endswith("m")
    return [r for r in found if ((number(r["p_energy"]) or 0.0) > 0.0) == isomer]


def describe(name):
    z, n = key(name)
    state = ground[(z, n)]
    half = number(state["half_life_sec"])
    branches = []
    if name == "Pa-234m":
        # Transition isomérique de 0,16 % négligée.
        half = number(rows(name, "bm")[0]["half_life_sec"])
        branches = [("U-234", 100.0)]
    elif half is not None:
        for i in (1, 2, 3):
            mode, share = state[f"decay_{i}"], number(state[f"decay_{i}_%"])
            if mode not in STEP or share is None or share < SMALL:
                continue
            dz, dn = STEP[mode]
            daughter = f"{SYMBOL[z + dz]}-{z + dz + n + dn}"
            if daughter == "Pa-234":
                daughter = "Pa-234m"
            branches.append((daughter, share))
    return {"z": z, "a": z + n, "half": half, "branches": branches,
            "mass": number(state["atomic_mass"]) * 1e-6}


nuclides, todo = {}, list(ROOTS)
while todo:
    name = todo.pop()
    if name in nuclides:
        continue
    nuclides[name] = describe(name)
    todo += [d for d, _ in nuclides[name]["branches"]]

# Ordre topologique : toujours le parent avant ses descendants.
order, seen = [], set()


def visit(name):
    if name in seen:
        return
    seen.add(name)
    for daughter, _ in nuclides[name]["branches"]:
        visit(daughter)
    order.append(name)


for name in sorted(nuclides, key=lambda s: (-nuclides[s]["a"], -nuclides[s]["z"], s)):
    visit(name)
order.reverse()


def emissions(name):
    a = nuclides[name]["a"]
    sums = {"alpha": 0.0, "beta": 0.0, "electron": 0.0}
    photons, endpoint = [], 0.0
    if nuclides[name]["half"] is None:
        return sums, photons, endpoint
    for r in rows(name, "a"):
        e, i = number(r["energy"]), number(r["intensity"])
        if e and i:
            sums["alpha"] += e * i / 100 * a / (a - 4)
    for kind in ("bm", "bp"):
        for r in rows(name, kind):
            e, i = number(r["mean_energy"]), number(r["intensity_beta"])
            top = number(r.get("max_energy"))
            if e and i:
                sums["beta"] += e * i / 100
                if i >= 1.0 and top:
                    endpoint = max(endpoint, top)
    for r in rows(name, "e"):
        e, i = number(r["energy"]), number(r["intensity"])
        if e and i:
            sums["electron"] += e * i / 100
    for kind in ("g", "x"):
        for r in rows(name, kind):
            e, i = number(r["energy"]), number(r["intensity"])
            if e and i:
                photons.append((e, i / 100))
    return sums, photons, endpoint


def rust(value):
    text = f"{value:.6e}" if value else "0.0"
    return text


out = ["//! Table **générée** (ne pas modifier à la main) à partir des données ENSDF et",
       "//! d'évaluation des états fondamentaux servies par LiveChart (AIEA) :",
       "//! <https://nds.iaea.org/relnsd/vcharthtml/api_v0_guide.html>.",
       "//! Énergies moyennes en keV par désintégration ; raies `(keV, photons)`.",
       "",
       "use crate::Nuclide;",
       "",
       "#[rustfmt::skip]",
       "pub(crate) const NUCLIDES: &[Nuclide] = &["]
for name in order:
    info = nuclides[name]
    sums, photons, endpoint = emissions(name)
    total = sum(e * i for e, i in photons)
    kept = sorted((e, i) for e, i in photons if e >= 10 and e * i >= 1e-3 * total)
    branches = info["branches"]
    norm = sum(s for _, s in branches)
    daughters = ", ".join(f"({order.index(d)}, {rust(s / norm)})" for d, s in branches)
    lines = ", ".join(f"({rust(e)}, {rust(i)})" for e, i in kept)
    half = "f64::INFINITY" if info["half"] is None or not branches and info["half"] is None else rust(info["half"])
    out.append(
        f'    Nuclide {{ name: "{name.upper()}", z: {info["z"]}, a: {info["a"]}, '
        f'atomic_mass: {info["mass"]:.6f}, half_life: {half}, daughters: &[{daughters}], '
        f'alpha: {rust(sums["alpha"])}, beta: {rust(sums["beta"])}, '
        f'electron: {rust(sums["electron"])}, photon: {rust(total)}, '
        f'beta_endpoint: {rust(endpoint)}, lines: &[{lines}] }},')
    print(f"{name:8} T={info['half']} a={sums['alpha']:.1f} b={sums['beta']:.1f} "
          f"e={sums['electron']:.1f} ph={total:.1f} n={len(kept)} -> {branches}")
out.append("];")
with open(DATA, "w", encoding="utf-8", newline="\n") as file:
    file.write("\n".join(out) + "\n")


def attenuation(name, url):
    """Lignes (MeV, mu/rho, muen/rho) en cm²/g, de 10 keV à 10 MeV."""
    text = fetch(name, url)
    found = []
    pre = re.findall(r"<PRE>(.*?)</PRE>", text, re.S | re.I)
    body = html.unescape("\n".join(pre))
    pattern = r"(\d\.\d+E[+-]\d\d)\s+(\d\.\d+E[+-]\d\d)\s+(\d\.\d+E[+-]\d\d)\s*$"
    for line in body.splitlines():
        match = re.search(pattern, line)
        if match:
            e, mu, muen = (float(x) for x in match.groups())
            if 0.00999 <= e <= 10.001:
                found.append((e, mu, muen))
    assert len(found) > 15, (name, len(found))
    return found


def rows_of(found):
    return ", ".join(f"({rust(e * 1000)}, {rust(mu)}, {rust(en)})" for e, mu, en in found)


coef = ["//! Table **générée** (ne pas modifier à la main) : coefficients massiques",
        "//! d'atténuation et d'absorption d'énergie des photons, NIST SRD 126",
        "//! (Hubbell et Seltzer), <https://physics.nist.gov/PhysRefData/XrayMassCoef/>,",
        "//! et portées CSDA dans l'air sec, NIST ESTAR et ASTAR (SRD 124).",
        "//! Lignes photons : `(keV, mu/rho cm²/g, muen/rho cm²/g)`.",
        ""]
for label, page in [("AIR", "air"), ("WATER", "water"), ("CONCRETE", "concrete"),
                    ("BOROSILICATE", "pyrex")]:
    found = attenuation(f"c_{page}.html",
                        f"{NIST}/PhysRefData/XrayMassCoef/ComTab/{page}.html")
    coef += ["#[rustfmt::skip]",
             f"pub(crate) const {label}: &[(f64, f64, f64)] = &[{rows_of(found)}];"]
coef += ["", "/// Par numéro atomique, de 1 à 92.", "#[rustfmt::skip]",
         "pub(crate) const ELEMENTS: [&[(f64, f64, f64)]; 92] = ["]
for z in range(1, 93):
    found = attenuation(f"z{z:02}.html",
                        f"{NIST}/PhysRefData/XrayMassCoef/ElemTab/z{z:02}.html")
    coef.append(f"    &[{rows_of(found)}],")
coef.append("];")
for label, script, prog in [("ELECTRON_RANGE", "e_table-t.pl", "ESTAR"),
                            ("ALPHA_RANGE", "ap_table-t.pl", "ASTAR")]:
    text = fetch(f"{prog}.html", f"{NIST}/cgi-bin/Star/{script}",
                 {"prog": prog, "matno": "104", "ShowDefault": "on", "Energies": ""})
    found = []
    for line in re.sub(r"<br>", "\n", text).splitlines():
        cells = line.split()
        if len(cells) >= 5 and all(re.fullmatch(r"\d\.\d+E[+-]\d\d", c) for c in cells[:5]):
            energy = float(cells[0])
            # CSDA : 5e colonne pour les électrons et pour les alpha.
            found.append((energy * 1000, float(cells[4])))
    found = [(e, r) for e, r in found if 10 <= e <= 10000]
    assert len(found) > 20, (prog, len(found))
    coef += ["", "/// `(keV, portée CSDA en g/cm²)`.", "#[rustfmt::skip]",
             f"pub(crate) const {label}: &[(f64, f64)] = &[",
             "    " + ", ".join(f"({rust(e)}, {rust(r)})" for e, r in found), "];"]
with open(COEF, "w", encoding="utf-8", newline="\n") as file:
    file.write("\n".join(coef) + "\n")
