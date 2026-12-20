# Projet drone S500, Groupe 1 (ULC-ICAM), 2026-2027  -- version corrigée

import collections, collections.abc
collections.MutableMapping = collections.abc.MutableMapping

import csv, math, secrets, time     # secrets : génération du code PIN
import glob, os, socket, subprocess # lancement automatique du simulateur
from datetime import datetime
from dronekit import connect, VehicleMode, LocationGlobalRelative
from geopy.geocoders import Nominatim
from pymavlink import mavutil

# --- Connexion au simulateur de Mission Planner ---
# Le programme lance lui-même le simulateur téléchargé par Mission Planner, à l'adresse de départ.
# Ports : le simulateur est lancé avec --serial0 tcp:0 (port 5760, réservé à Mission Planner).
# Ce script se connecte sur le port 5763. Ne pas "corriger" l'un vers l'autre sans tester :
# si la connexion échoue, vérifier d'abord quels ports ArduCopter.exe ouvre réellement.
CONNEXION = "tcp:127.0.0.1:5763"
DOSSIER_SITL = ""                  # vide : recherche automatique dans Documents\Mission Planner\sitl

# --- Paramètres de mission ---
MAX_ADRESSES = 3                   # nombre maximum de COMMANDES traitées (confirmées ou en attente)
POIDS_COLIS_MAX = 0.6              # kg, charge maximale transportée
POIDS_TOTAL = 1.706                # kg, poids total, colis de 0,6 kg compris. Information seulement :
                                   # la puissance PUISSANCE_W est calculée pour ce poids maximal
                                   # (un colis plus léger donne une estimation prudente)
ECART_DEPART_MAX = 50              # m, écart toléré entre le drone virtuel et l'adresse de départ
ALTITUDE_MIN = 5                   # m, altitude de croisière minimale
ALTITUDE_MAX = 15                  # m, altitude de croisière maximale
ALTITUDE_MAX_ABSOLUE = 30          # m, filet de sécurité : le drone ne la dépasse jamais
VITESSE_DEMANDEE_MIN = 3           # m/s, vitesse de croisière minimale
VITESSE_DEMANDEE_MAX = 5           # m/s, vitesse de croisière maximale
VITESSE_MAX_ABSOLUE = 7            # m/s, filet de sécurité : le drone ne la dépasse jamais
RAYON_ARRIVEE = 3                  # m, précision d'arrivée
JOURNAL = "journal_livraisons.txt" # traçabilité des livraisons et des obstacles
TRACE = "trace_mission.csv"        # trajectoire et mesures des capteurs
FICHIER_OBSTACLES = "obstacles.csv"

# --- Énergie ---
CAPACITE_WH = 59.2                 # Wh, batterie LiPo 4S 4 Ah 14,8 V : E = C x U
PUISSANCE_W = 334                  # W
AUTONOMIE = round(CAPACITE_WH / PUISSANCE_W * 3600)   # s, t = E / P = 638 s, soit 10,6 min
RESERVE = 20                       # % de l'AUTONOMIE (en temps) gardés en réserve pour la planification
BATTERIE_CRITIQUE = 10             # % de batterie : en dessous, le drone se pose sur place pendant le retour
SEUIL_TEMPS_CRITIQUE = 0.95        # part de l'AUTONOMIE au-delà de laquelle le drone se pose sur place

# --- Détection d'obstacles ---
PORTEE_MIN = 0.2                   # m, portée minimale du TF-Luna
PORTEE_MAX = 8                     # m, portée maximale du TF-Luna
DISTANCE_ARRET = 2                 # m, arrêt devant l'obstacle

# --- Choix de conception ---
MARGE_FREINAGE = 2.0               # m, le drone glisse après l'ordre d'arrêt (1,3 à 1,6 m mesurés à 3 m/s en SITL)
DECLENCHEMENT = DISTANCE_ARRET + MARGE_FREINAGE   # m, distance à laquelle l'arrêt est ordonné
VITESSE_OBSTACLE_MAX = 2.0         # m/s, vitesse en présence d'obstacle : valeur à la détection (PORTEE_MAX)
VITESSE_OBSTACLE_MIN = 1.0         # m/s, vitesse en présence d'obstacle : valeur près de l'arrêt (DECLENCHEMENT)
VITESSE_CONTOURNEMENT = 2.0        # m/s, vitesse pendant un contournement et le périmètre de sécurité
ATTENTE_OBSTACLE = 10              # s, attente devant un obstacle avant de contourner (ou de repartir)
DECALAGE = 6.0                     # m, déport latéral d'un contournement
DEPASSEMENT = 12.0                 # m, avance après le déport pour dépasser l'obstacle
MAX_CONTOURNEMENTS = 2             # par trajet, ensuite on abandonne la livraison
RAYON_OBSTACLE = 2.0               # m, rayon des obstacles virtuels
DUREE_OBSTACLE_TEMP = 5            # s, durée de l'obstacle "temporaire"
PERIODE = 0.2                      # s, période de lecture des capteurs (5 Hz)
M_PAR_DEG = 111320.0               # mètres par degré de latitude

# --- Arrivée chez l'utilisateur (valeurs À CONFIRMER par le groupe) ---
DISTANCE_APPROCHE = 10.0           # m, distance de l'adresse où le drone affiche "Drone presque arrivé"
RAYON_PERIMETRE = 5.0              # m, rayon du périmètre de sécurité autour de l'adresse
ESSAIS_PIN = 3                     # nombre d'essais pour le code PIN

geolocator = Nominatim(user_agent="ulc-icam-groupe1-drone-livraison")
t0, b0 = None, None                # heure (hors temps au sol) et batterie au 1er décollage
REF = None                         # (lat, lon) du point de départ du drone = origine du repère local
OBSTACLES = []                     # obstacles virtuels
TRACE_DATA = []


# ----------------------------------------------------------------------
# Utilitaires
# ----------------------------------------------------------------------
def distance(lat1, lon1, lat2, lon2):
    """Distance en mètres entre deux points GPS (formule de Haversine)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin((p2 - p1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 6371000 * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def cap_vers(lat1, lon1, lat2, lon2):
    """Cap (0-360°, 0 = nord) pour aller du point 1 au point 2."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    x = math.sin(dl) * math.cos(p2)
    y = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(x, y)) + 360) % 360


def vers_local(lat, lon, ref):
    """GPS -> (nord, est) en mètres par rapport à ref (valable sur quelques km)."""
    return ((lat - ref[0]) * M_PAR_DEG,
            (lon - ref[1]) * M_PAR_DEG * math.cos(math.radians(ref[0])))


def vers_gps(nord, est, ref):
    """(nord, est) en mètres par rapport à ref -> GPS."""
    return (ref[0] + nord / M_PAR_DEG,
            ref[1] + est / (M_PAR_DEG * math.cos(math.radians(ref[0]))))


def decaler(lat, lon, cap, metres):
    """Point GPS situé à `metres` mètres de (lat, lon) dans la direction `cap` (degrés)."""
    a = math.radians(cap)
    return vers_gps(metres * math.cos(a), metres * math.sin(a), (lat, lon))


def ecart_cap(a, b):
    """Écart signé entre deux caps, entre -180 et 180 degrés."""
    return (a - b + 180) % 360 - 180


def journaliser(texte):
    with open(JOURNAL, "a", encoding="utf-8") as f:
        f.write(datetime.now().strftime("%Y-%m-%d %H:%M:%S  ") + texte + "\n")


def ecrire_csv(fichier, entete, lignes):
    with open(fichier, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(entete)
        w.writerows(lignes)


def demander_nombre(question, mini, maxi):
    while True:
        try:
            v = float(input(question).replace(",", "."))
            if mini <= v <= maxi:
                return v
        except ValueError:
            pass
        print("  Entrez un nombre entre {} et {}.".format(mini, maxi))


def texte_dist(d):
    return "> {} m".format(PORTEE_MAX) if d is None else "{:.1f} m".format(d)


# ----------------------------------------------------------------------
# Batterie et estimation de durée
# ----------------------------------------------------------------------
def niveau_batterie(vehicle):
    """Pourcentage de batterie, ou None si le simulateur ne le fournit pas."""
    n = vehicle.battery.level
    return None if n is None or n < 0 else n


def temps_perimetre():
    """Durée estimée (s) du périmètre de sécurité, de l'atterrissage et de l'attente du code PIN."""
    return ((2 * RAYON_PERIMETRE + 4 * RAYON_PERIMETRE * math.sqrt(2)) / VITESSE_CONTOURNEMENT) + 20


def temps_par_obstacle():
    """Durée estimée (s) d'un obstacle rencontré : attente puis contournement complet."""
    return ATTENTE_OBSTACLE + (2 * DECALAGE + DEPASSEMENT) / VITESSE_CONTOURNEMENT


def obstacles_sur_segment(p1, p2):
    """Nombre d'obstacles (hors murs latéraux) qui coupent le segment p1 -> p2 ((lat, lon) chacun).
    Sert à estimer le temps perdu : seuls les obstacles encore devant le drone comptent."""
    if REF is None:
        return 0
    n1, e1 = vers_local(p1[0], p1[1], REF)
    n2, e2 = vers_local(p2[0], p2[1], REF)
    dn, de = n2 - n1, e2 - e1
    longueur2 = dn * dn + de * de
    nb = 0
    for o in OBSTACLES:
        if not o.sur_trajet or not o.actif():
            continue
        if longueur2 == 0:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((o.nord - n1) * dn + (o.est - e1) * de) / longueur2))
        if math.hypot(o.nord - (n1 + t * dn), o.est - (e1 + t * de)) <= o.rayon:
            nb += 1
    return nb


def batterie_critique(vehicle):
    """True si la batterie (niveau mesuré, ou temps de vol écoulé) est presque épuisée."""
    n = niveau_batterie(vehicle)
    if n is not None and n <= BATTERIE_CRITIQUE:
        return True
    return t0 is not None and time.time() - t0 > AUTONOMIE * SEUIL_TEMPS_CRITIQUE


def peut_continuer(vehicle, ici, depart, altitude, vitesse, cible=None):
    """
    Vérifie si le drone peut terminer la livraison en cours (aller jusqu'à `cible`, la livrer),
    puis rentrer au départ en gardant RESERVE % de l'autonomie.
    Sans `cible` : vérifie seulement le retour direct de la position actuelle au départ.
    Avant le premier décollage (t0 inconnu), c'est plan_valide() qui protège.
    """
    if t0 is None:
        return True

    utilisable = AUTONOMIE * (1 - RESERVE / 100)
    temps_ecoule = time.time() - t0
    pos = (ici.lat, ici.lon)

    if cible is not None:
        aller = distance(*pos, *cible)
        retour = distance(*cible, *depart)            # on rentre depuis l'adresse livrée
        nb = obstacles_sur_segment(pos, cible) + obstacles_sur_segment(cible, depart)
        temps_livraison = 4 * altitude + temps_perimetre()
    else:
        aller = 0.0
        retour = distance(*pos, *depart)
        nb = obstacles_sur_segment(pos, depart)
        temps_livraison = altitude                     # atterrissage final

    temps_necessaire = (temps_ecoule
                        + (aller + retour) / vitesse
                        + temps_livraison
                        + nb * temps_par_obstacle())
    return temps_necessaire <= utilisable


def enregistrer(ici, vehicle, avant, arriere):
    """Ajoute un point à la trace : temps, position (m depuis le départ), cap, capteurs, vitesse."""
    n, e = vers_local(ici.lat, ici.lon, REF)
    TRACE_DATA.append((round(time.time() - (t0 or time.time()), 1), round(n, 1), round(e, 1),
                       round(vehicle.heading or 0), "" if avant is None else round(avant, 2),
                       "" if arriere is None else round(arriere, 2), round(vehicle.groundspeed, 2)))


def bilan_mission():
    """Durée, distance parcourue, vitesse moyenne en déplacement et énergie estimée (EEM)."""
    paires = list(zip(TRACE_DATA, TRACE_DATA[1:]))
    dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in paires)
    temps = sum(b[0] - a[0] for a, b in paires if b[0] - a[0] < 2)
    duree = time.time() - (t0 or time.time())
    energie = PUISSANCE_W * duree / 3600
    return "duree {:.0f} s | distance {:.0f} m | vitesse moyenne {:.1f} m/s | energie estimee {:.1f} Wh ({:.0f} % de {} Wh)".format(
        duree, dist, dist / temps if temps else 0.0, energie, 100 * energie / CAPACITE_WH, CAPACITE_WH)


# ----------------------------------------------------------------------
# Capteurs TF-Luna simulés (avant et arrière) et obstacles virtuels
# ----------------------------------------------------------------------
class Obstacle:
    """Cylindre vertical virtuel (nord, est, rayon) en mètres depuis REF.
    `temporaire` : disparaît DUREE_OBSTACLE_TEMP secondes après le premier arrêt du drone.
    `sur_trajet` : False pour un mur latéral (sert seulement à tester le choix du côté)."""

    def __init__(self, nord, est, rayon, temporaire=False, sur_trajet=True):
        self.nord, self.est, self.rayon = nord, est, rayon
        self.temporaire, self.sur_trajet = temporaire, sur_trajet
        self.t_arret = None

    def signaler_arret(self):
        if self.temporaire and self.t_arret is None:
            self.t_arret = time.time()

    def actif(self):
        return not (self.temporaire and self.t_arret is not None
                    and time.time() - self.t_arret > DUREE_OBSTACLE_TEMP)


def mesure(pn, pe, cap):
    """Distance au premier obstacle touché par un rayon de direction `cap`, ou None si rien
    n'est vu entre PORTEE_MIN et PORTEE_MAX (zone aveugle : on renvoie PORTEE_MIN, par prudence)."""
    a = math.radians(cap)
    dn, de = math.cos(a), math.sin(a)
    touches = []
    for o in OBSTACLES:
        if not o.actif():
            continue
        wn, we = o.nord - pn, o.est - pe
        proj = wn * dn + we * de                    # distance le long du rayon
        perp2 = wn * wn + we * we - proj * proj     # distance² du centre de l'obstacle au rayon
        if proj >= 0 and perp2 <= o.rayon ** 2:
            touches.append(max(proj - math.sqrt(o.rayon ** 2 - perp2), 0.0))
    d = min(touches, default=None)
    return None if d is None or d > PORTEE_MAX else max(d, PORTEE_MIN)


def lire_capteurs(vehicle):
    """Simule les 2 TF-Luna : (avant, arrière) en mètres, None = rien détecté.
    Le capteur avant regarde dans le cap du drone, l'arrière à l'opposé.
    SEMESTRE 2 : remplacer le contenu par la lecture des vrais TF-Luna (UART/I2C)."""
    p = vehicle.location.global_relative_frame
    pn, pe = vers_local(p.lat, p.lon, REF)
    cap = vehicle.heading or 0
    return mesure(pn, pe, cap), mesure(pn, pe, cap + 180)


def creer_obstacles(scenario, cible):
    """Obstacles virtuels sur le 1er trajet (départ -> 1re livraison).
    1 aucun | 2 un obstacle | 3 deux obstacles | 4 un obstacle temporaire |
    5 un obstacle + un mur à gauche."""
    if scenario == 1:
        return []
    n, e = vers_local(cible[0], cible[1], REF)
    L = math.hypot(n, e)
    if L < 40:
        print("  Trajet trop court (< 40 m) : aucun obstacle placé.")
        return []
    un, ue = n / L, e / L              # direction du trajet ; la gauche est (ue, -un)

    def point(frac, lateral=0.0, along=0.0, **kw):
        return Obstacle(un * (L * frac + along) + ue * lateral,
                        ue * (L * frac + along) - un * lateral, RAYON_OBSTACLE, **kw)

    if scenario == 2:
        return [point(0.5)]
    if scenario == 3:
        return [point(0.35), point(0.5)]         # les 2 sont sur la trajectoire initiale
    if scenario == 4:
        return [point(0.5, temporaire=True)]
    # scénario 5 : le mur à gauche force le contournement par la droite
    return [point(0.5)] + [point(0.5, 7.0, a, sur_trajet=False) for a in (-8, -4, 0, 4, 8)]


# ----------------------------------------------------------------------
# Connexion, adresses et plan de vol
# ----------------------------------------------------------------------
def lire_coordonnees(texte):
    """'latitude, longitude' (copié de Google Maps par exemple) -> (lat, lon), sinon None.
    Avec un point-virgule comme séparateur, les virgules décimales sont acceptées."""
    if ";" in texte:
        morceaux = texte.replace(",", ".").split(";")
    else:
        morceaux = texte.split(",")
    if len(morceaux) != 2:
        return None
    try:
        lat, lon = float(morceaux[0]), float(morceaux[1])
    except ValueError:
        return None
    return (lat, lon) if -90 <= lat <= 90 and -180 <= lon <= 180 else None


def nominatim(requete):
    """Exécute une requête Nominatim ; None en cas d'erreur réseau."""
    try:
        resultat = requete()
    except Exception as e:
        print("  Erreur réseau :", e)
        resultat = None
    time.sleep(1)                  # Nominatim : 1 requête/s maximum
    return resultat


def chercher(texte):
    """Adresse réelle ou coordonnées GPS -> (texte, lat, lon), ou None.
    Pour une adresse, Nominatim (OpenStreetMap, limité à la RD Congo) renvoie le lieu le plus
    probable ; l'adresse trouvée est affichée pour contrôle."""
    coords = lire_coordonnees(texte)
    if coords:
        lieu = nominatim(lambda: geolocator.reverse(coords, timeout=10))
        print("  ->", lieu.address if lieu else "coordonnées acceptées (adresse inconnue)")
        return (texte,) + coords
    lieu = nominatim(lambda: geolocator.geocode(texte, country_codes="cd", timeout=10))
    if lieu is None:
        print("  Introuvable : précisez la commune et la ville, ou collez les coordonnées GPS "
              "du lieu (latitude, longitude).")
        return None
    print("  ->", lieu.address)
    return (texte, lieu.latitude, lieu.longitude)


def saisir_depart():
    """Adresse de départ choisie par l'utilisateur -> (texte, lat, lon)."""
    lieu = None
    while lieu is None:
        nom = input("Saisir l'adresse de départ (ou latitude, longitude) : ").strip()
        lieu = chercher(nom) if nom else None
    return lieu


def option_home(depart):
    """Option « Extra command line » de Mission Planner qui place le drone à l'adresse de départ
    (310 m : altitude approximative de Kinshasa)."""
    return "--home={:.6f},{:.6f},310,0".format(depart[1], depart[2])


def generer_pin(deja_pris):
    """Code PIN à 4 chiffres, différent pour chaque livraison."""
    while True:
        pin = "{:04d}".format(secrets.randbelow(10000))
        if pin not in deja_pris:
            return pin


def saisir_destinations():
    """Jusqu'à MAX_ADRESSES commandes. Pour chacune : confirmer la commande ; si elle n'est pas
    confirmée, elle est mise en attente (elle compte dans la limite de MAX_ADRESSES) et on passe
    à la commande suivante ; si elle est confirmée, on saisit l'adresse puis un code PIN unique
    est généré. Un colis refusé pour son poids ne consomme pas de commande : on redemande.
    Renvoie les livraisons confirmées : (adresse, lat, lon, pin)."""
    livraisons, poids_total, nb = [], 0.0, 0
    while nb < MAX_ADRESSES:
        reponse = input("\nCommande {} : confirmer la commande ? (o/n, Entrée pour terminer) : ".format(
            nb + 1)).strip().lower()
        if not reponse:
            if livraisons:
                break
            print("  Au moins une commande confirmée est requise.")
            continue               # au moins une commande confirmée obligatoire
        if reponse != "o":
            nb += 1
            print("  Commande en attente")
            journaliser("ATTENTE commande {} | non confirmee".format(nb))
            continue               # commande suivante
        lieu = None
        while lieu is None:
            nom = input("Saisir l'adresse de livraison {} (ou latitude, longitude) : ".format(
                nb + 1)).strip()
            lieu = chercher(nom) if nom else None
        poids = demander_nombre("Poids du colis (kg) : ", 0, 100)
        if round(poids_total + poids, 3) > POIDS_COLIS_MAX:
            print("  Refusé : {:.2f} kg à transporter, maximum {} kg.".format(
                poids_total + poids, POIDS_COLIS_MAX))
            continue
        nb += 1
        pin = generer_pin([l[3] for l in livraisons])      # GÉNÉRATION DU CODE de l'utilisateur
        # SIMULATION SEULEMENT : sur le vrai système, le PIN est envoyé au client, pas affiché ici.
        print("  Code PIN unique généré :", pin)
        poids_total += poids
        livraisons.append(lieu + (pin,))
    return livraisons


def simulateur_ouvert():
    """True si un simulateur tourne déjà sur cet ordinateur (port 5763)."""
    try:
        socket.create_connection(("127.0.0.1", 5763), timeout=1).close()
        return True
    except OSError:
        return False


def trouver_simulateur():
    """Chemin de ArduCopter.exe, téléchargé par Mission Planner au premier lancement de la
    simulation, ou None."""
    maison = os.path.expanduser("~")
    dossiers = [DOSSIER_SITL] if DOSSIER_SITL else [
        chemin for base in (maison, os.path.join(maison, "OneDrive*"))
        for chemin in glob.glob(os.path.join(base, "Documents", "Mission Planner", "sitl"))]
    for dossier in dossiers:
        exe = os.path.join(dossier, "ArduCopter.exe")
        if os.path.isfile(exe):
            return exe
    return None


def lancer_simulateur(depart):
    """Lance le simulateur avec le drone à l'adresse trouvée par geolocator, comme le fait
    Mission Planner. Renvoie le processus, ou None si ArduCopter.exe est introuvable."""
    exe = trouver_simulateur()
    if exe is None:
        return None
    sitl = os.path.dirname(exe)
    travail = os.path.join(sitl, "livraison_drone")       # fichiers de cette simulation
    os.makedirs(travail, exist_ok=True)
    commande = [exe, "-M+", "-O{:.6f},{:.6f},310,0".format(depart[1], depart[2]), "-s1",
                "--serial0", "tcp:0"]
    reglages = glob.glob(os.path.join(glob.escape(sitl), "**", "copter.parm"), recursive=True)
    if reglages:
        commande += ["--defaults", reglages[0]]
    env = dict(os.environ, HOME=travail, PATH=sitl + os.pathsep + os.environ.get("PATH", ""))
    with open(os.path.join(travail, "simulateur.log"), "w") as log:
        return subprocess.Popen(commande, cwd=travail, env=env, stdin=subprocess.DEVNULL,
                                stdout=log, stderr=subprocess.STDOUT)


def arreter_simulateur(simulateur):
    if simulateur is not None and simulateur.poll() is None:
        simulateur.terminate()


def connecter(depart):
    """Place le drone virtuel à l'adresse de départ et s'y connecte. Renvoie (vehicle, simulateur).
    Si le simulateur ne peut pas être lancé automatiquement, on le lance dans Mission Planner."""
    while simulateur_ouvert():
        input("\nUne simulation tourne déjà (fenêtre ArduCopter, Mission Planner ou reste d'une "
              "exécution précédente) : fermez-la, puis appuyez sur Entrée... ")
    print("\nLancement du simulateur à l'adresse de départ...")
    simulateur = None
    try:
        simulateur = lancer_simulateur(depart)
    except OSError as e:
        print("Lancement impossible :", e)
    if simulateur is not None:
        fin = time.time() + 60
        while time.time() < fin and simulateur.poll() is None:
            if simulateur_ouvert():
                time.sleep(2)
                try:
                    vehicle = connect(CONNEXION, wait_ready=True, timeout=60)
                except Exception as e:
                    print("Connexion impossible :", e)
                    break
                print("Connecté au drone virtuel")
                print("Pour voir le drone dans Mission Planner : choisir TCP en haut à droite, Connect, "
                      "adresse 127.0.0.1, port 5760.")
                return vehicle, simulateur
            time.sleep(1)
        arreter_simulateur(simulateur)

    print("\nLancement automatique impossible. Dans Mission Planner, onglet Simulation :")
    print("  1. Coller dans « Extra command line » :  " + option_home(depart))
    print("  2. Lancer le multirotor et attendre le drone sur la carte")
    input("Puis appuyer sur Entrée ici... ")
    try:
        return connect(CONNEXION, wait_ready=True, timeout=60), None
    except Exception as e:
        raise SystemExit("Connexion impossible ({}) : la simulation est-elle lancée dans "
                         "Mission Planner ?".format(e))


def plan_valide(vehicle, points, altitude, vitesse):
    """Affiche le plan de vol et refuse s'il dépasse l'autonomie utilisable (EEM)."""
    etapes = [("Départ",) + REF] + points + [("Retour",) + REF]
    total, nb = 0, 0
    for (_, la1, lo1), (nom, la2, lo2) in zip(etapes, etapes[1:]):
        d = distance(la1, lo1, la2, lo2)
        total += d
        nb += obstacles_sur_segment((la1, lo1), (la2, lo2))    # obstacles réellement sur ce tronçon
        print("  -> {:<28} {:6.0f} m".format(nom[:28], d))
    duree = (total / vitesse + 2 * altitude * (len(points) + 1)      # un vol par adresse + le retour
             + temps_perimetre() * len(points) + nb * temps_par_obstacle())
    utilisable = AUTONOMIE * (1 - RESERVE / 100)
    n = niveau_batterie(vehicle)
    print("  Total {:.0f} m, durée estimée {:.1f} min (autonomie utilisable {:.2f} min), "
          "énergie {:.1f} Wh, batterie {}".format(
              total, duree / 60, utilisable / 60, PUISSANCE_W * duree / 3600,
              "inconnue" if n is None else "{} %".format(n)))
    if duree > utilisable:
        print("Autonomie insuffisante : choisissez des adresses plus proches ou moins d'adresses.")
        return False
    if n is not None and n < 50:
        print("Batterie trop faible pour décoller.")
        return False
    return input("Décoller ? (o/n) : ").strip().lower() == "o"


# ----------------------------------------------------------------------
# Pilotage
# ----------------------------------------------------------------------
def changer_mode(vehicle, mode):
    vehicle.mode = VehicleMode(mode)
    for _ in range(20):
        if vehicle.mode.name == mode:
            return True
        time.sleep(0.5)
    print("Mode", mode, "refusé")
    return False


def decoller(vehicle, altitude):
    global t0, b0
    altitude = min(altitude, ALTITUDE_MAX_ABSOLUE)
    while not vehicle.is_armable:          # GPS et capteurs prêts ?
        print("Drone non prêt...")
        time.sleep(2)
    if not changer_mode(vehicle, "GUIDED"):
        return False
    vehicle.armed = True
    while not vehicle.armed:
        time.sleep(1)
    if t0 is None:
        t0, b0 = time.time(), niveau_batterie(vehicle)
    print("Décollage activé")
    vehicle.simple_takeoff(altitude)
    while vehicle.location.global_relative_frame.alt < altitude * 0.95:
        if vehicle.mode.name != "GUIDED":
            return False
        time.sleep(1)
    print("Altitude atteinte")
    return True


def tourner_vers(vehicle, cap, tolerance=10, delai=15):
    """Tourne le nez du drone vers `cap` (degrés) et attend qu'il y soit. Le capteur avant
    regarde alors dans cette direction. Renvoie False si le cap n'est pas atteint à temps."""
    try:
        msg = vehicle.message_factory.command_long_encode(
            0, 0, mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
            cap % 360, 0, 1, 0, 0, 0, 0)       # cap absolu, sens horaire
        vehicle.send_mavlink(msg)
    except Exception as e:
        print("  Orientation impossible :", e)
        return False
    fin = time.time() + delai
    while time.time() < fin:
        if vehicle.mode.name != "GUIDED":
            return False
        if abs(ecart_cap(vehicle.heading or 0, cap)) <= tolerance:
            return True
        time.sleep(PERIODE)
    return False


def immobiliser(vehicle):
    """Consigne de vitesse nulle : le drone freine sur place, sans revenir vers un point
    (une consigne de position derrière lui le ferait pivoter de 180°)."""
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0, 0, 0, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111000111,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)       # vitesses seules, toutes à 0
    vehicle.send_mavlink(msg)


def arreter(vehicle):
    """Arrête le drone sur place et attend l'immobilisation."""
    fin = time.time() + 10
    immobiliser(vehicle)
    while time.time() < fin:
        time.sleep(PERIODE)
        immobiliser(vehicle)
        if vehicle.groundspeed < 0.2:
            break


def decider(avant, vitesse):
    """Vitesse à suivre d'après le capteur avant :
    - rien de détecté : vitesse de croisière ;
    - obstacle détecté : VITESSE_OBSTACLE_MAX (2 m/s) à la détection (PORTEE_MAX), puis la vitesse
      baisse progressivement jusqu'à VITESSE_OBSTACLE_MIN (1 m/s) à DECLENCHEMENT m ;
    - obstacle à DECLENCHEMENT m ou moins : 0 = arrêt."""
    if avant is None:
        return vitesse
    if avant <= DECLENCHEMENT:
        return 0.0
    part = (avant - DECLENCHEMENT) / (PORTEE_MAX - DECLENCHEMENT)    # 1 à la détection, 0 au déclenchement
    v_obstacle = VITESSE_OBSTACLE_MIN + (VITESSE_OBSTACLE_MAX - VITESSE_OBSTACLE_MIN) * part
    return min(vitesse, v_obstacle)


def attendre_obstacle(vehicle, cap0):
    """Maintient la position pendant ATTENTE_OBSTACLE secondes (10 s), puis regarde si la voie
    est libre. True si le capteur avant, orienté vers `cap0`, ne voit plus rien dans les 8 m
    pendant 3 lectures de suite (obstacle temporaire disparu) : le drone continue sa trajectoire.
    False si l'obstacle est toujours là (le drone va le contourner) ou si le mode change."""
    for o in OBSTACLES:
        o.signaler_arret()
    debut = time.time()
    while time.time() - debut < ATTENTE_OBSTACLE:
        if vehicle.mode.name != "GUIDED":
            return False
        immobiliser(vehicle)
        if abs(ecart_cap(vehicle.heading or 0, cap0)) > 20:    # nez dévié : on le remet vers cap0
            tourner_vers(vehicle, cap0)
        time.sleep(PERIODE)
    if abs(ecart_cap(vehicle.heading or 0, cap0)) > 20:
        tourner_vers(vehicle, cap0)
    for _ in range(3):
        if vehicle.mode.name != "GUIDED":
            return False
        immobiliser(vehicle)
        avant, _arriere = lire_capteurs(vehicle)
        if avant is not None:
            return False
        time.sleep(PERIODE)
    print("  Voie libre, reprise du vol")
    return True


def contourner_obstacle(vehicle, altitude, cap0):
    """Contournement avec deux capteurs seulement : après l'attente de 10 s, le drone pivote de 90°
    sur place vers la droite, ce qui fait regarder le capteur avant à droite et le capteur arrière
    à gauche. Il choisit le côté libre, s'y décale de DECALAGE m (6 m), avance de DEPASSEMENT m
    (12 m) dans le sens initial, puis se décale de DECALAGE m dans l'autre sens pour revenir sur
    sa trajectoire initiale.
    `cap0` : cap initial (vers la cible). Renvoie True si le contournement est terminé."""
    ici = vehicle.location.global_relative_frame
    tourner_vers(vehicle, cap0 + 90)
    droite, gauche = lire_capteurs(vehicle)
    libres = {}
    for cote, d, delta in (("droite", droite, 90), ("gauche", gauche, -90)):
        if d is None or d > DECALAGE + 1:          # assez de place pour se décaler
            libres[cote] = (float("inf") if d is None else d, delta)
    journaliser("CONTOURNEMENT mesures : droite {} | gauche {} | cote choisi {}".format(
        texte_dist(droite), texte_dist(gauche),
        max(libres, key=lambda c: libres[c][0]) if libres else "aucun"))
    if not libres:
        print("  Aucun côté libre : contournement impossible")
        return False
    cote = max(libres, key=lambda c: libres[c][0])  # le plus dégagé, la droite en cas d'égalité
    cap_cote = (cap0 + libres[cote][1]) % 360
    print("  Contournement par la {}".format(cote))
    p1 = decaler(ici.lat, ici.lon, cap_cote, DECALAGE)
    if aller_a(vehicle, *p1, altitude, VITESSE_CONTOURNEMENT, contourner=False, rayon=1.0) != "ok":
        return False
    p2 = decaler(p1[0], p1[1], cap0, DEPASSEMENT)
    if aller_a(vehicle, *p2, altitude, VITESSE_CONTOURNEMENT, contourner=False, rayon=1.0) != "ok":
        return False
    p3 = decaler(p2[0], p2[1], (cap_cote + 180) % 360, DECALAGE)    # retour sur la trajectoire initiale
    print("  Retour sur la trajectoire initiale")
    return aller_a(vehicle, *p3, altitude, VITESSE_CONTOURNEMENT, contourner=False, rayon=1.0) == "ok"


def aller_a(vehicle, lat, lon, altitude, vitesse, depart=None, contourner=True, rayon=RAYON_ARRIVEE,
            retour=False):
    """Vole jusqu'au point en surveillant les obstacles.
    Renvoie 'ok', 'batterie', 'mode', 'timeout' ou 'obstacle'.
    Avec `depart`, s'arrête dès que la batterie ne suffit plus pour livrer puis rentrer.
    Avec `retour=True` (vol de retour), s'arrête si la batterie devient critique."""
    vitesse = min(vitesse, VITESSE_MAX_ABSOLUE)
    altitude = min(altitude, ALTITUDE_MAX_ABSOLUE)
    ici = vehicle.location.global_relative_frame
    limite = time.time() + distance(ici.lat, ici.lon, lat, lon) / vitesse * 2 + 60
    cible = LocationGlobalRelative(lat, lon, altitude)

    def partir(v):
        """Nez vers la cible (le capteur avant regarde dans le sens du trajet), puis départ."""
        p = vehicle.location.global_relative_frame
        tourner_vers(vehicle, cap_vers(p.lat, p.lon, lat, lon))
        vehicle.simple_goto(cible, groundspeed=v)

    v_cmd, nb, dernier_affichage = vitesse, 0, 0
    partir(v_cmd)
    while True:
        if vehicle.mode.name != "GUIDED":
            return "mode"          # failsafe ou pilote
        ici = vehicle.location.global_relative_frame
        reste = distance(ici.lat, ici.lon, lat, lon)
        if reste <= rayon:
            return "ok"

        avant, arriere = lire_capteurs(vehicle)
        enregistrer(ici, vehicle, avant, arriere)
        v = decider(avant, vitesse)
        if v == 0:
            cap0 = cap_vers(ici.lat, ici.lon, lat, lon)
            arreter(vehicle)
            tourner_vers(vehicle, cap0)    # le drone peut pivoter en freinant : on remet le nez vers la cible
            avant, arriere = lire_capteurs(vehicle)
            journaliser("OBSTACLE arret a {} (avant) | arriere {}".format(
                texte_dist(avant), texte_dist(arriere)))
            print("  OBSTACLE à {} : arrêt, attente de {} s".format(texte_dist(avant), ATTENTE_OBSTACLE))
            if attendre_obstacle(vehicle, cap0):
                v_cmd = vitesse
                limite += ATTENTE_OBSTACLE
                partir(v_cmd)
                continue
            if vehicle.mode.name != "GUIDED" or not contourner or nb >= MAX_CONTOURNEMENTS:
                return "obstacle"
            if not contourner_obstacle(vehicle, altitude, cap0):
                return "obstacle"
            nb += 1
            limite += 60
            v_cmd = vitesse
            partir(v_cmd)
            continue
        if abs(v - v_cmd) > 0.3:           # ne renvoie la consigne que si la vitesse change
            v_cmd = v
            vehicle.simple_goto(cible, groundspeed=v_cmd)

        if time.time() - dernier_affichage >= 1:
            dernier_affichage = time.time()
            print("  {:6.0f} m | {:4.1f} m/s | batterie {} | avant {} | arrière {}".format(
                reste, vehicle.groundspeed, niveau_batterie(vehicle),
                "-" if avant is None else "{:.1f} m".format(avant),
                "-" if arriere is None else "{:.1f} m".format(arriere)))
        if depart and not peut_continuer(vehicle, ici, depart, altitude, vitesse, cible=(lat, lon)):
            return "batterie"
        if retour and batterie_critique(vehicle):
            return "batterie"
        if time.time() > limite:
            return "timeout"
        time.sleep(PERIODE)


def atterrir(vehicle, mode="LAND"):
    """Atterrit et attend le désarmement automatique au sol."""
    changer_mode(vehicle, mode)
    while vehicle.armed:
        time.sleep(1)


def faire_perimetre(vehicle, lat, lon, altitude):
    """Fait le tour de l'adresse (4 points à RAYON_PERIMETRE m) en surveillant les obstacles."""
    ici = vehicle.location.global_relative_frame
    cap0 = cap_vers(lat, lon, ici.lat, ici.lon)     # on commence par le point le plus proche
    for angle in (0, 90, 180, 270, 360):
        point = decaler(lat, lon, cap0 + angle, RAYON_PERIMETRE)
        resultat = aller_a(vehicle, *point, altitude, VITESSE_CONTOURNEMENT, contourner=False, rayon=1.0)
        if resultat != "ok":
            return resultat
    return "ok"


def ouvrir_boite():
    """Ouverture simulée de la boîte du colis.
    SUR LE VRAI DRONE : remplacer le contenu par la commande du mécanisme d'ouverture."""
    print("  Boîte du colis ouverte (simulation)")


def verifier_pin(pin):
    for essai in range(1, ESSAIS_PIN + 1):
        code = input("  Saisir le code PIN : ").strip()     # DEMANDE DU CODE à l'utilisateur
        if code == pin:
            print("  Utilisateur confirmé")
            return True
        print("  Code incorrect ({}/{})".format(essai, ESSAIS_PIN))
    return False


def livrer(vehicle, numero, nom, lat, lon, pin, altitude, vitesse, depart):
    """Une livraison complète. Renvoie 'ok' ou la cause de l'échec."""
    global t0
    # vol jusqu'à DISTANCE_APPROCHE de l'adresse, avec évitement des obstacles
    resultat = aller_a(vehicle, lat, lon, altitude, vitesse, depart, rayon=DISTANCE_APPROCHE)
    if resultat != "ok":
        return resultat
    ici = vehicle.location.global_relative_frame
    print("  Drone presque arrivé (à {:.1f} m de l'adresse)".format(distance(ici.lat, ici.lon, lat, lon)))
    arreter(vehicle)

    print("  Périmètre de sécurité ({} m)".format(RAYON_PERIMETRE))
    resultat = faire_perimetre(vehicle, lat, lon, altitude)
    if resultat != "ok":
        return resultat
    resultat = aller_a(vehicle, lat, lon, altitude, VITESSE_CONTOURNEMENT, contourner=False, rayon=1.0)
    if resultat != "ok":
        return resultat
    arreter(vehicle)

    print("  Drone arrivé")
    print("  MESSAGE : votre colis est arrivé à l'adresse", nom)
    print("  Le drone atterrit")
    atterrir(vehicle)
    print("  Drone posé")
    pose = time.time()
    if verifier_pin(pin):
        ouvrir_boite()
        print("  Commande déposée")
        print("  Livraison réussie enregistrée")
        journaliser("LIVREE  colis {} | {} | batterie {}".format(numero, nom, niveau_batterie(vehicle)))
        resultat = "ok"
    else:
        print("  La boîte reste fermée")
        resultat = "code PIN incorrect"    # la boîte reste fermée, le colis est ramené
    input("  Appuyer sur Entrée quand la zone est dégagée pour le redécollage... ")
    t0 += time.time() - pose               # le temps passé au sol ne compte pas comme du vol
    return resultat


def retour_et_atterrissage(vehicle, depart, altitude, vitesse):
    print("\n--- RETOUR ---")
    print("Le drone rentre au point de départ")
    if not vehicle.armed:                  # posé chez un utilisateur
        if batterie_critique(vehicle):
            print("Batterie trop faible pour redécoller : le drone reste au sol")
            journaliser("URGENCE batterie critique au sol : pas de redecollage, recuperation manuelle")
            return
        if not decoller(vehicle, altitude):
            print("Redécollage impossible")
            journaliser("URGENCE redecollage impossible")
            if vehicle.armed:
                atterrir(vehicle)
            return
    resultat = "mode"
    if vehicle.mode.name == "GUIDED":
        resultat = aller_a(vehicle, *depart, altitude, vitesse, retour=True)
    if resultat == "obstacle":             # retour bloqué : on se pose sur place
        print("Retour bloqué par un obstacle : atterrissage sur place")
        journaliser("URGENCE retour bloque : atterrissage sur place")
    elif resultat == "batterie":           # batterie critique : inutile de continuer, on se pose
        print("Batterie critique pendant le retour : atterrissage sur place")
        journaliser("URGENCE batterie critique pendant le retour : atterrissage sur place")
    # secours : RTL, l'autopilote rentre seul (sans évitement), seulement si mode/délai en cause
    atterrir(vehicle, "LAND" if resultat in ("ok", "obstacle", "batterie") else "RTL")
    print("Drone posé")


# ----------------------------------------------------------------------
# Programme principal
# ----------------------------------------------------------------------
def main():
    global REF, OBSTACLES
    journaliser("=" * 20 + " NOUVELLE EXECUTION " + "=" * 20)
    depart_choisi = saisir_depart()
    vehicle, simulateur = connecter(depart_choisi)
    try:
        print("Attente d'un signal GPS...")
        while True:                        # attendre un fix GPS 3D et une position valide
            pos = vehicle.location.global_relative_frame
            if vehicle.gps_0.fix_type >= 3 and pos.lat and pos.lon and (abs(pos.lat) + abs(pos.lon)) > 1e-4:
                break
            time.sleep(1)
        REF = depart = (pos.lat, pos.lon)
        ecart = distance(*depart, *depart_choisi[1:])
        if ecart > ECART_DEPART_MAX:
            print("Le drone virtuel est à {:.0f} m de l'adresse de départ. Relancez la simulation avec {} "
                  "puis relancez le programme.".format(ecart, option_home(depart_choisi)))
            return
        print("Drone prêt à l'adresse de départ :", depart_choisi[0])
        if simulateur is not None:
            input("Appuyer sur Entrée quand Mission Planner est connecté (ou tout de suite, sans carte)... ")

        if not changer_mode(vehicle, "GUIDED"):
            return

        print("\nPoids total : {} kg, colis compris | colis : {} kg maximum".format(POIDS_TOTAL, POIDS_COLIS_MAX))
        altitude = demander_nombre("Saisir l'altitude de croisière ({} à {} m) : ".format(
            ALTITUDE_MIN, ALTITUDE_MAX), ALTITUDE_MIN, ALTITUDE_MAX)
        vitesse = demander_nombre("Saisir la vitesse de croisière ({} à {} m/s) : ".format(
            VITESSE_DEMANDEE_MIN, VITESSE_DEMANDEE_MAX), VITESSE_DEMANDEE_MIN, VITESSE_DEMANDEE_MAX)

        print("\nSimulation, choisir les obstacles :")
        print("  1 : aucun obstacle")
        print("  2 : un obstacle")
        print("  3 : deux obstacles")
        print("  4 : un obstacle temporaire")
        print("  5 : un obstacle et un mur à gauche")
        scenario = 0
        while scenario not in (1, 2, 3, 4, 5):
            scenario = demander_nombre("Choix : ", 1, 5)
        scenario = int(scenario)

        livraisons = saisir_destinations()
        if not livraisons:
            print("Aucune livraison confirmée : le drone ne décolle pas.")
            return
        OBSTACLES = creer_obstacles(scenario, livraisons[0][1:3])
        journaliser("DEBUT   depart {} | scenario {} | {} obstacle(s) | altitude {} m | vitesse {:.1f} m/s".format(
            depart_choisi[0], scenario, len(OBSTACLES), altitude, vitesse))

        if not plan_valide(vehicle, [l[:3] for l in livraisons], altitude, vitesse):
            return
        ecrire_csv(FICHIER_OBSTACLES, ["nord_m", "est_m", "rayon_m"],
                   [[round(o.nord, 1), round(o.est, 1), o.rayon] for o in OBSTACLES])

        for i, (nom, lat, lon, pin) in enumerate(livraisons, 1):
            print("\n-> Livraison {} : {}".format(i, nom))
            ici = vehicle.location.global_relative_frame
            if not peut_continuer(vehicle, ici, depart, altitude, vitesse, cible=(lat, lon)):
                journaliser("ANNULEE colis {} | {} | batterie".format(i, nom))
                break
            if not vehicle.armed and not decoller(vehicle, altitude):    # affiche « Décollage activé »
                journaliser("ECHEC   colis {} | {} | decollage".format(i, nom))
                break
            resultat = livrer(vehicle, i, nom, lat, lon, pin, altitude, vitesse, depart)
            if resultat == "ok":
                continue                   # livraison enregistrée dans livrer(), on poursuit
            print("  Livraison échouée :", resultat)
            journaliser("ECHEC   colis {} | {} | {}".format(i, nom, resultat))
            if resultat not in ("obstacle", "code PIN incorrect"):
                break                      # batterie, mode ou délai : retour immédiat

        if t0 is not None:
            retour_et_atterrissage(vehicle, depart, altitude, vitesse)
            journaliser("FIN     batterie {} | {}".format(niveau_batterie(vehicle), bilan_mission()))
    except BaseException:
        try:
            if vehicle.armed:              # Ctrl+C ou erreur : retour automatique
                vehicle.mode = VehicleMode("RTL")
        except Exception as e:             # connexion perdue : ne pas masquer l'erreur d'origine
            print("Impossible de passer en RTL :", e)
        raise
    finally:
        if TRACE_DATA:
            ecrire_csv(TRACE, ["t_s", "nord_m", "est_m", "cap_deg", "avant_m", "arriere_m", "vitesse_ms"],
                       TRACE_DATA)
            print("Trace enregistrée :", TRACE)
        vehicle.close()
        arreter_simulateur(simulateur)


if __name__ == "__main__":
    main()
