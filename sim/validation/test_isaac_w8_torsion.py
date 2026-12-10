"""
Suite W8 — le frottement de torsion des contacts dans PhysX (lancer_posture.sh
--torsion ; docs/validation_dex3.md, §8).

L'hypothèse, après l'essai W7 du 9 décembre 2026 (le carton tourne entre les
paumes Dex3-1 sous son seul poids, même serré à 12 N) : la rotation autour de
la ligne des mains est une rotation autour de la normale des contacts, et
PhysX ne retient en torsion un contact à un seul point d'ancrage que si
physxCollision:torsionalPatchRadius ou minTorsionalPatchRadius sont non nuls
(0 par défaut, et le dépôt ne les réglait nulle part). Les en-têtes du SDK le
disent (banc_torsion) ; ce banc le mesure, sans robot.
Mesuré le 9 décembre 2026, 19 h 19 (docs/validation_dex3.md §9) : HYPOTHÈSE
INFIRMÉE. Les rayons ne changent rien ; un point ne retient rien, rayon ou
pas ; un contact étalé retient par ses points d'ancrage (plaque 0,638 N·m,
paume Dex3-1 0,531, main caoutchouc 0,357 à 8,8 N, posées à plat).

Onze montages, côte à côte et sans lien entre eux (banc_torsion.cas_banc) :
le carton de T1 (0,5 kg), pesanteur coupée (la torsion seule), serré entre
deux formes poussées de SERRAGE_N (10 N) chacune le long de sa largeur, sur
une glissière (elles ne tournent pas) ; au frottement des bancs (0,8 : la main
0,8 combinée au plus petit avec le carton 1,0). Formes : plaque plate de
8 × 8 cm, sphère de 3 cm (un point de contact), la paume Dex3-1 et la main
caoutchouc (leurs maillages unitree_ros, enveloppe convexe) ; sans rayon de
torsion, puis avec les rayons réalistes des mains (banc_torsion.RAYONS_*), et
10 mm sur la sphère (la proportion), et le rayon sur le carton seul (la règle
de combinaison des deux formes). Puis, sur chaque carton, un couple croissant
autour de la normale des contacts (banc_dex3_prise.EssaiCouple : 0,02 N·m/s,
glissement à 1° de rotation, dans les deux sens). D'abord, le contrôle de
l'outil de couple : un carton libre, 0,005 N·m pendant 0,5 s, doit tourner de
½ C t² / I à 15 % près.

Jeu « orientation » (AXIS_W8_JEU=orientation, lancer_posture.sh --contact ;
docs/validation_dex3.md §9.4) : les mêmes montages et le même essai, mais la
main caoutchouc posée à plat, comme au T1 (inclinée de 12,3°, banc_torsion.
MAIN_T1), redressée comme l'OS la pose désormais, puis inclinée de 3 et 6° ;
la paume Dex3-1 à plat et inclinée de 3°. Le critère : celui de l'essai de
4 m (2 × 0,13 N·m) ; « L'ORIENTATION EXPLIQUE » si à plat et redressée le
passent et pas comme au T1. Résultats : contact_w8.csv et le journal.

Résultats dans /isaac-sim/videos : torsion_w8.csv (chaque montage toutes les
0,1 s : couple, rotation, forces normales, points de contact et leur
étendue), torsion_w8.json (le facteur de PhysX et la règle de combinaison,
que W7 lit), et le journal : chaque montage face à sa théorie, « HYPOTHÈSE
CONFIRMÉE » ou « INFIRMÉE », « BANC DE TORSION : MESURÉ » ou « NON MESURÉ ».

  docker exec isim-isaac-sim-1 /isaac-sim/python.sh \\
      /isaac-sim/axis_os/test_isaac_w8_torsion.py
"""
import csv
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, "/isaac-sim")

from axis_os.hal.drivers.isaac_sim.bridge import start_simulation_app  # noqa: E402
import banc_dex3_prise as B  # noqa: E402
import banc_torsion as T  # noqa: E402

SORTIE = Path("/isaac-sim/videos")
MAILLAGES = Path("/isaac-sim/meshes")
DT = 0.005                       # le pas de physique de W7 (GR00T WBC, 200 Hz)
ESPACE_M = 2.0                   # entre deux montages
HAUT_M = 1.0
REPOS_S = 1.0                    # serrage atteint, avant tout couple
DUREE_MAX_S = 2.0 * T.COUPLE_MAX_NM / T.RAMPE_NM_S + 15.0
FICHIERS = {"paume Dex3": ("left_hand_palm_link.STL", "right_hand_palm_link.STL"),
            "main caoutchouc": ("left_rubber_hand.STL", "right_rubber_hand.STL")}
# Le jeu de montages : « torsion » (défaut, le premier W8) ou « orientation ».
ORIENTATION = os.environ.get("AXIS_W8_JEU", "torsion") == "orientation"
FICHIER_CSV = "contact_w8.csv" if ORIENTATION else "torsion_w8.csv"
FAIL = 0


def check(label, cond):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}")
    if not cond:
        FAIL += 1


def matrice(q):
    """Rotation (3 × 3) d'un quaternion (w, x, y, z)."""
    w, x, y, z = (float(v) for v in q)
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def main():
    simulation_app = start_simulation_app(headless=True)
    import numpy as np
    import omni.usd
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade
    from isaacsim.core.api import World
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import DynamicCuboid, DynamicSphere
    from omni.physx import get_physx_simulation_interface

    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=0.02)
    stage = omni.usd.get_context().get_stage()
    mat_carton = PhysicsMaterial(prim_path="/World/Materiaux/carton", static_friction=1.0,
                                 dynamic_friction=0.8, restitution=0.0)
    mat_main = PhysicsMaterial(prim_path="/World/Materiaux/main", static_friction=T.MU,
                               dynamic_friction=T.MU, restitution=0.0)
    PhysxSchema.PhysxMaterialAPI.Apply(stage.GetPrimAtPath("/World/Materiaux/main")) \
        .CreateFrictionCombineModeAttr().Set("min")
    raisons = []

    def corps_libre(chemin, amortissement=0.0):
        """Pesanteur coupée, jamais endormi, sans amortissement en rotation."""
        api = PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(chemin))
        api.CreateDisableGravityAttr().Set(True)
        api.CreateSleepThresholdAttr().Set(0.0)
        api.CreateAngularDampingAttr().Set(0.0)
        api.CreateLinearDampingAttr().Set(amortissement)

    def force_api(chemin, force=(0.0, 0.0, 0.0)):
        api = PhysxSchema.PhysxForceAPI.Apply(stage.GetPrimAtPath(chemin))
        api.CreateForceEnabledAttr().Set(True)
        api.CreateWorldFrameEnabledAttr().Set(True)
        api.CreateModeAttr().Set("force")
        api.CreateForceAttr().Set(Gf.Vec3f(*force))
        attr = api.CreateTorqueAttr()
        attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
        return attr

    def maillage(chemin, fichier, cible, normale, rotation=None):
        """Une forme de contact tirée d'un maillage : corps rigide (Xform) et
        sa collision, enveloppe convexe ; le corps tourné de `rotation` (3 × 3,
        repère du carton ; None : à plat), le maillage inchangé (la même
        enveloppe qu'à plat, comme sur le robot) ; posée pour que son point
        le plus avancé le long de `normale` soit en `cible`. Rend la position
        du corps."""
        sommets, triangles = T.lire_stl(MAILLAGES / fichier)
        r = np.eye(3) if rotation is None else np.asarray(rotation, dtype=float)
        pos = np.asarray(cible, dtype=float) - T.sommet_contact(sommets @ r.T, normale)
        xf = UsdGeom.Xform.Define(stage, chemin)
        xf.AddTranslateOp().Set(Gf.Vec3d(*(float(v) for v in pos)))
        if rotation is not None:
            xf.AddOrientOp().Set(Gf.Quatf(*(float(v) for v in T.quaternion_wxyz(r))))
        UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr().Set(0.2)
        m = UsdGeom.Mesh.Define(stage, chemin + "/forme")
        m.CreatePointsAttr([Gf.Vec3f(*map(float, p)) for p in sommets])
        m.CreateFaceVertexCountsAttr([3] * len(triangles))
        m.CreateFaceVertexIndicesAttr([int(i) for i in np.asarray(triangles).reshape(-1)])
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr().Set("convexHull")
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(
            UsdShade.Material(stage.GetPrimAtPath("/World/Materiaux/main")),
            UsdShade.Tokens.weakerThanDescendants, "physics")
        return pos

    def glissiere(chemin, corps, pos, rotation=None):
        """Le corps ne fait que glisser le long de y (largeur du carton) ;
        tourné de `rotation`, il le reste (le repère de la glissière, côté
        corps, en est l'inverse)."""
        j = UsdPhysics.PrismaticJoint.Define(stage, chemin)
        j.CreateAxisAttr("Y")
        j.CreateBody1Rel().SetTargets([Sdf.Path(corps)])
        j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos)))
        j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
        q1 = (1.0, 0.0, 0.0, 0.0) if rotation is None else T.quaternion_wxyz(np.asarray(rotation).T)
        j.CreateLocalRot1Attr(Gf.Quatf(*(float(v) for v in q1)))

    # ---- les montages, posés avant world.reset() ----------------------------
    montages = []
    rots = {}                        # chemin d'une forme tournée : sa rotation
    for i, cas in enumerate(T.cas_orientation() if ORIENTATION else T.cas_banc()):
        x0 = ESPACE_M * i
        racine = f"/World/m{i}"
        carton = world.scene.add(DynamicCuboid(
            prim_path=f"{racine}/carton", name=f"carton{i}", position=np.array([x0, 0.0, HAUT_M]),
            size=1.0, scale=np.array([B.PROFONDEUR, B.LARGEUR, B.HAUTEUR]), mass=B.MASSE_KG,
            color=np.array([0.72, 0.52, 0.30]), physics_material=mat_carton))
        corps_libre(f"{racine}/carton")
        couple_attr = force_api(f"{racine}/carton")
        formes = {}
        if cas["forme"] is not None:
            for cote, signe in (("left", 1.0), ("right", -1.0)):
                chemin = f"{racine}/{cote}"
                face_y = signe * (B.LARGEUR / 2.0 + 0.001)
                if cas["forme"] == "plaque":
                    pos = np.array([x0, face_y + signe * T.PLAQUE_M[1] / 2.0, HAUT_M])
                    world.scene.add(DynamicCuboid(
                        prim_path=chemin, name=f"{cote}{i}", position=pos, size=1.0,
                        scale=np.array(T.PLAQUE_M), mass=0.2, color=np.array([0.6, 0.6, 0.65]),
                        physics_material=mat_main))
                elif cas["forme"] == "sphère":
                    pos = np.array([x0, face_y + signe * T.SPHERE_M, HAUT_M])
                    world.scene.add(DynamicSphere(
                        prim_path=chemin, name=f"{cote}{i}", position=pos, radius=T.SPHERE_M,
                        mass=0.2, color=np.array([0.6, 0.6, 0.65]), physics_material=mat_main))
                else:
                    fichier = FICHIERS[cas["forme"]][0 if cote == "left" else 1]
                    rot = cas.get("rotation")
                    if rot is not None and cote == "right":
                        rot = T.MIROIR @ rot @ T.MIROIR
                    pos = maillage(chemin, fichier, (x0, face_y, HAUT_M), (0.0, -signe, 0.0), rot)
                    rots[chemin] = rot
                corps_libre(chemin, amortissement=2.0)
                force_api(chemin, (0.0, -signe * T.SERRAGE_N, 0.0))
                glissiere(f"{racine}/glissiere_{cote}", chemin, pos, rots.get(chemin))
                PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(chemin)) \
                    .CreateThresholdAttr().Set(0.0)
                formes[cote] = chemin
            if cas["rayon"] > 0.0:
                for chemin in formes.values():
                    T.regler_torsion(stage, chemin, {"": cas["rayon"]})
            if cas["rayon_carton"] > 0.0:
                T.regler_torsion(stage, f"{racine}/carton", {"": cas["rayon_carton"]})
        montages.append({"cas": cas, "carton": carton, "couple": couple_attr, "formes": formes,
                         "racine": racine})
    world.reset()
    print(f"  {T.reglages_scene(stage)}", flush=True)
    physx = get_physx_simulation_interface()

    def contacts():
        """{(montage, cote) : (force normale N, points, étendue m)} du dernier pas."""
        try:
            entetes, donnees = physx.get_contact_report()
        except Exception as exc:                 # noqa: BLE001
            raisons.append(f"rapport de contact : {type(exc).__name__}: {exc}")
            return {}
        cles = {}
        for k, m in enumerate(montages):
            for cote, chemin in m["formes"].items():
                cles[chemin] = (k, cote)
        sortie = {}
        for h in entetes:
            a = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            cle = cles.get(a) or cles.get(b)
            if cle is None:
                continue
            impulsion, points = [0.0, 0.0, 0.0], []
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                d = donnees[i]
                for k in range(3):
                    impulsion[k] += float(d.impulse[k])
                points.append([float(d.position[k]) for k in range(3)])
            f, n, e = sortie.get(cle, (0.0, 0, 0.0))
            p = np.asarray(points) if points else np.zeros((0, 3))
            etendue = max((float(np.linalg.norm(u - v)) for u in p for v in p), default=0.0)
            sortie[cle] = (f + abs(impulsion[1]) / DT, n + len(points), max(e, etendue))
        return sortie

    # ---- serrage, puis les couples ------------------------------------------
    t, releve = 0.0, []
    while t < REPOS_S:
        world.step(render=False)
        t += DT
    ref = [matrice(m["carton"].get_world_pose()[1]) for m in montages]
    axe = np.array([0.0, 1.0, 0.0])
    essais = [B.EssaiCouple(rampe_nm_s=T.RAMPE_NM_S, couple_max=T.COUPLE_MAX_NM)
              if m["cas"]["forme"] is not None else None for m in montages]
    au_depart = {}
    outil_rot = None
    t0 = t
    while t - t0 < DUREE_MAX_S:
        if all(e is None or e.fini for e in essais) and outil_rot is not None:
            break
        rots = [B.angle_autour(np.array(ref[k]), np.array(matrice(m["carton"].get_world_pose()[1])), axe)
                for k, m in enumerate(montages)]
        for k, m in enumerate(montages):
            if essais[k] is None:
                c = T.COUPLE_OUTIL_NM if t - t0 < T.DUREE_OUTIL_S else 0.0
                if t - t0 >= T.DUREE_OUTIL_S and outil_rot is None:
                    outil_rot = rots[k]
            else:
                c = essais[k].pas(t - t0, rots[k]) if not essais[k].fini else 0.0
            m["courant"] = c
            m["couple"].Set(Gf.Vec3f(0.0, float(c), 0.0))
        world.step(render=False)
        t += DT
        vus = contacts()
        if not au_depart and t - t0 > 0.5:
            au_depart = dict(vus)
        if int(round((t - t0) / DT)) % 20 == 0:
            for k, m in enumerate(montages):
                g, d = vus.get((k, "left"), (0.0, 0, 0.0)), vus.get((k, "right"), (0.0, 0, 0.0))
                releve.append({"t_s": f"{t - t0:.2f}", "cas": m["cas"]["nom"],
                               "couple_nm": f"{m['courant']:.4f}",
                               "rotation_deg": f"{math.degrees(rots[k]):.3f}",
                               "force_g_n": f"{g[0]:.2f}", "force_d_n": f"{d[0]:.2f}",
                               "points_g": g[1], "points_d": d[1],
                               "etendue_g_m": f"{g[2]:.4f}", "etendue_d_m": f"{d[2]:.4f}"})
    SORTIE.mkdir(parents=True, exist_ok=True)
    with open(SORTIE / FICHIER_CSV, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(releve[0]) if releve else ["t_s"])
        w.writeheader()
        w.writerows(releve)

    # ---- lecture -------------------------------------------------------------
    inertie = B.MASSE_KG * (B.PROFONDEUR ** 2 + B.HAUTEUR ** 2) / 12.0
    outil_ok, texte_outil = T.controle_outil(outil_rot, inertie)
    print(f"\n{'=' * 66}\n  RÉSULTATS {'CONTACT' if ORIENTATION else 'TORSION'} (μ {T.MU:g}, "
          f"{T.SERRAGE_N:g} N par forme)\n{'=' * 66}")
    print(f"  {texte_outil}")
    mesures, serrages_ok = {}, True
    for k, m in enumerate(montages):
        cas = m["cas"]
        if essais[k] is None:
            continue
        g = au_depart.get((k, "left"), (0.0, 0, 0.0))
        d = au_depart.get((k, "right"), (0.0, 0, 0.0))
        serre = all(abs(f[0] - T.SERRAGE_N) <= 0.2 * T.SERRAGE_N for f in (g, d))
        serrages_ok &= serre
        ret = B.retenu(essais[k].glissements, T.COUPLE_MAX_NM) if essais[k].fini else None
        th = T.theorie(cas)
        mesures[cas["nom"]] = {"retenu": ret, "points": [g[1], d[1]], "etendue_m": [g[2], d[2]],
                               "forces_n": [g[0], d[0]]}
        print(f"  {cas['nom']:38s} retenu {('%.3f' % ret) if ret is not None else '—':>6s} N·m"
              + (f" (théorie {th:.3f})" if th is not None else "")
              + f" ; serrage {g[0]:.1f} / {d[0]:.1f} N ; points {g[1]} / {d[1]}, étendus sur "
              f"{100 * g[2]:.1f} / {100 * d[2]:.1f} cm" + ("" if serre else " : SERRAGE NON TENU"))
    if ORIENTATION:
        explique, lignes = T.verdict_orientation(mesures, B.CRITERE * B.POUSSEE_PAS_NM)
        for ligne in lignes:
            print(f"  {ligne}")
    else:
        confirmee, facteur, regle, lignes = T.verdict(mesures)
        for ligne in lignes:
            print(f"  {ligne}")
        T.ecrire_resultat(SORTIE / T.FICHIER_W8, confirmee, facteur, regle, mesures)
    for r in raisons[:5]:
        print(f"  {r}")
    check("Outil de couple contrôlé (carton libre)", outil_ok)
    check(f"Serrage de {T.SERRAGE_N:g} N tenu par chaque forme (à 20 % près)", serrages_ok)
    check("Chaque montage mesuré dans les deux sens", all(v["retenu"] is not None for v in mesures.values()))
    if ORIENTATION:
        check("L'orientation jugée (à plat, comme au T1, redressée)", explique is not None)
        print(f"\n  BANC DE CONTACT : {'MESURÉ' if FAIL == 0 else 'NON MESURÉ'}")
        print(f"  ORIENTATION : {'NON JUGÉE' if explique is None else ('EXPLIQUE' if explique else 'N EXPLIQUE PAS TOUT')}")
        print(f"  relevé : {SORTIE / FICHIER_CSV}")
    else:
        check("L'hypothèse jugée (sphère sans rayon, 3 mm, 10 mm)", confirmee is not None)
        print(f"\n  BANC DE TORSION : {'MESURÉ' if FAIL == 0 else 'NON MESURÉ'}")
        print(f"  HYPOTHÈSE : {'NON JUGÉE' if confirmee is None else ('CONFIRMÉE' if confirmee else 'INFIRMÉE')}")
        print(f"  relevé : {SORTIE / FICHIER_CSV} ; résultat pour W7 : {SORTIE / T.FICHIER_W8}")
    print(f"\n{'=' * 66}")
    print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
    print("=" * 66)
    simulation_app.close()
    sys.exit(0 if FAIL == 0 else 1)


if __name__ == "__main__":
    main()
