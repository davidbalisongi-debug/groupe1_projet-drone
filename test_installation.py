import collections; import collections.abc; import math; import time; from datetime import datetime; from pathlib import Path
for nom in ('MutableMapping', 'MutableSequence', 'MutableSet', 'Mapping', 'Sequence'):
    if not hasattr(collections, nom):
        setattr(collections, nom, getattr(collections.abc, nom))
try:
    from dronekit import connect, VehicleMode, LocationGlobalRelative; from geopy.geocoders import Nominatim
except ImportError as exc:
    raise SystemExit('Bibliothèque manquante. Installez avec : python -m pip install dronekit geopy pymavlink future') from exc
CONNEXION = 'udp:127.0.0.1:14551'
MIN_PORTES = 2
MAX_PORTES = 6
MAX_TOURS = 10
ALTITUDE_MAX = 220.0
MARGE_SOL = 15.0
VITESSE_MAX = 25.0
VITESSE_RETOUR = 8.0
VITESSE_MONTEE_ESTIMEE = 2.0
AUTONOMIE = 25 * 60
RESERVE = 15.0
DELAI_CONNEXION = 60
DELAI_GPS = 60
DELAI_ARMEMENT = 30
DELAI_DECOLLAGE = 45
JOURNAL = Path('journal_courses.txt')
ADRESSE_AUTORISEE = '127.0.0.1'
geolocator = Nominatim(user_agent='ulc-icam-drone-course-sitl')
t0 = None
b0 = None
def chrono(secondes):
    secondes = max(0.0, float(secondes)); return '{:d}:{:05.2f}'.format(int(secondes // 60), secondes % 60)
def verifier_connexion_locale(chaine):
    if ADRESSE_AUTORISEE not in chaine:
        raise ValueError('Connexion refusée : cette version est réservée au SITL local (127.0.0.1).')
def distance(lat1, lon1, lat2, lon2):
    p1 = math.radians(lat1); p2 = math.radians(lat2); a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2; a = max(0.0, min(1.0, a)); return 6371000.0 * 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
def relief_max(vehicle, chemin):
    reponses = {}; points = []
    def ecoute(_vehicle, _name, message):
        try:
            cle = (int(message.lat), int(message.lon)); hauteur = float(message.terrain_height)
            if not math.isfinite(hauteur):
                return
            reponses[cle] = hauteur
        except (AttributeError, TypeError, ValueError, OverflowError):
            return
    for (lat1, lon1), (lat2, lon2) in zip(chemin, chemin[1:]):
        longueur = distance(lat1, lon1, lat2, lon2); segments = max(1, int(longueur / 50.0))
        for i in range(segments + 1):
            lat = lat1 + (lat2 - lat1) * i / segments; lon = lon1 + (lon2 - lon1) * i / segments; cle = (int(lat * 10000000.0), int(lon * 10000000.0))
            if cle not in points:
                           points.append(cle)
    if not points:
        print('  Aucun point à analyser.'); return None
    vehicle.add_message_listener('TERRAIN_REPORT', ecoute)
    try:
        for numero, cle in enumerate(points, start=1):
            print(f'  Analyse du point {numero}/{len(points)}...'); message = vehicle.message_factory.terrain_check_encode(cle[0], cle[1]); vehicle.send_mavlink(message); debut = time.time()
            while time.time() - debut < 5:
                if cle in reponses:
                    break
                time.sleep(0.2)
            if cle not in reponses:
                print('  Donnée de relief manquante.'); print('  Analyse du parcours interrompue.'); return None
    except Exception as exc:
        print("  Erreur pendant l'analyse du relief :", exc); return None
    finally:
        vehicle.remove_message_listener('TERRAIN_REPORT', ecoute)
    hauteur_depart = reponses.get(points[0])
    if hauteur_depart is None:
        print('  Altitude du terrain de départ indisponible.'); return None
    hauteur_max = max((reponses[point] for point in points))
    ecart = hauteur_max - hauteur_depart
    print(f'  Hauteur du terrain au départ : {hauteur_depart:.2f} m')
    print(f'  Hauteur maximale du terrain : {hauteur_max:.2f} m')
    print(f'  Dénivelé positif maximal : {ecart:.2f} m')
    return max(0.0, ecart)
def batterie_pour(vehicle, metres, altitude, vitesse):
    niveau = vehicle.battery.level
    if t0 is None or b0 is None or niveau is None or (time.time() - t0 < 20) or (b0 <= niveau) or (vitesse <= 0):
        return 30.0
    temps_ecoule = time.time() - t0
    conso_par_seconde = (b0 - niveau) / temps_ecoule
    temps_horizontal = max(0.0, metres) / vitesse
    temps_vertical = max(0.0, altitude) / VITESSE_MONTEE_ESTIMEE
    temps_estime = temps_horizontal + temps_vertical + 15.0
    besoin = temps_estime * conso_par_seconde + RESERVE
    return min(100.0, max(RESERVE, besoin))
def demander_nombre(question, mini, maxi, entier=False):
    while True:
        try:
            valeur = float(input(question).replace(',', '.'))
            if mini <= valeur <= maxi:
                if entier and (not valeur.is_integer()):
                    raise ValueError
                return int(valeur) if entier else valeur
        except ValueError:
            pass
        print('  Entrez un nombre valide entre {} et {}.'.format(mini, maxi))
def saisir_portes():
    portes = []
    while len(portes) < MAX_PORTES:
        nom = input('Adresse de la porte {} (Entrée pour terminer) : '.format(len(portes) + 1)).strip()
        if not nom:
            if len(portes) >= MIN_PORTES:
                break
            print('  Il faut saisir au moins {} portes.'.format(MIN_PORTES)); continue
        try:
            lieu = geolocator.geocode(nom, country_codes='cd', timeout=10)
        except Exception as exc:
            print('  Erreur de géocodage ou de réseau :', exc); lieu = None
        time.sleep(1.1)
        if lieu is None:
            print('  Adresse introuvable. Réessayez.'); continue
        latitude = float(lieu.latitude); longitude = float(lieu.longitude)
        if not (math.isfinite(latitude) and math.isfinite(longitude) and (-90 <= latitude <= 90) and (-180 <= longitude <= 180)):
            print('  Coordonnées GPS invalides. Réessayez.'); continue
        if any((abs(latitude - p[1]) < 1e-05 and abs(longitude - p[2]) < 1e-05 for p in portes)):
            print("  Cette porte est trop proche d'une porte déjà enregistrée."); continue
        print('  Adresse trouvée :', lieu.address); print('  Latitude :', latitude); print('  Longitude :', longitude); portes.append((nom, latitude, longitude))
    if len(portes) < MIN_PORTES:
        raise ValueError('Nombre insuffisant de portes.')
    print('\nRécapitulatif des portes :')
    for numero, porte in enumerate(portes, start=1):
        print('  Porte {} : latitude {:.7f}, longitude {:.7f}'.format(numero, porte[1], porte[2]))
    return portes
def preparer_circuit(vehicle, depart, portes, tours, altitude, vitesse):
    print('\nAnalyse du relief du circuit...'); chemin = [depart] + [porte[1:] for porte in portes] + [portes[0][1:], depart]; relief = relief_max(vehicle, chemin)
    if relief is None:
        print('  Relief inconnu : circuit non validé.'); print('  Vérifiez la prise en charge de TERRAIN_CHECK par le SITL.'); return None
    if altitude < relief + MARGE_SOL:
        altitude = relief + MARGE_SOL; print('  Altitude recalculée à {:.1f} m.'.format(altitude))
    if altitude > ALTITUDE_MAX:
        print("  Limite d'altitude configurée dépassée : course refusée."); return None
    boucle = portes + [portes[0]]
    longueur_tour = sum((distance(a[1], a[2], b[1], b[2]) for a, b in zip(boucle, boucle[1:])))
    distance_depart = distance(depart[0], depart[1], portes[0][1], portes[0][2])
    total = 2.0 * distance_depart + longueur_tour * tours
    duree = total / vitesse + 2.0 * altitude / VITESSE_MONTEE_ESTIMEE + 10.0 * len(portes) * tours
    niveau = vehicle.battery.level
    niveau_texte = 'inconnu' if niveau is None else '{:.0f} %'.format(niveau)
    print('  Tour estimé : {:.0f} m x {} tours'.format(longueur_tour, tours))
    print('  Distance totale estimée : {:.0f} m'.format(total))
    print('  Durée indicative : {:.1f} min'.format(duree / 60.0))
    print('  Batterie télémétrée : {}'.format(niveau_texte))
    if duree > AUTONOMIE * 0.75:
        print('  Durée estimée trop importante : course refusée.'); return None
    if niveau is None or niveau < 60:
        print('  Batterie inconnue ou inférieure à 60 % : refus.'); return None
    confirmation = input('Valider ce scénario de simulation ? (o/n) : ').strip().lower(); return altitude if confirmation == 'o' else None

def changer_mode(vehicle, mode, delai=10):
    try:
        vehicle.mode = VehicleMode(mode)
    except Exception as exc:
        print('Impossible de demander le mode {} : {}'.format(mode, exc))
        return False

    debut = time.time()
    while time.time() - debut < delai:
        if vehicle.mode.name == mode:
            return True
        time.sleep(0.5)

    print('Mode {} non confirmé.'.format(mode))
    return False

def attendre_gps(vehicle, delai=DELAI_GPS):
    debut = time.time()
    while time.time() - debut < delai:
        try:
            if vehicle.gps_0.fix_type >= 3:
                return True
        except Exception:
            pass
        print('Attente du GPS 3D...'); time.sleep(1)
    return False
def decoller(vehicle, altitude):
    global t0, b0; debut = time.time()
    while not vehicle.is_armable:
        if time.time() - debut > DELAI_ARMEMENT:
            print('Véhicule non armable : délai dépassé.'); return False
        time.sleep(1)
    if not changer_mode(vehicle, 'GUIDED'):
        return False
    vehicle.armed = True; debut = time.time()
    while not vehicle.armed:
        if vehicle.mode.name != 'GUIDED':
            print("Mode GUIDED perdu pendant l'armement."); return False
        if time.time() - debut > DELAI_ARMEMENT:
            print('Armement non confirmé.'); return False
        time.sleep(0.5)
    t0 = time.time(); b0 = vehicle.battery.level; vehicle.simple_takeoff(altitude); debut = time.time()
    while time.time() - debut < DELAI_DECOLLAGE:
        if vehicle.mode.name != 'GUIDED':
            print('Le mode GUIDED a été quitté pendant le décollage.'); return False
        hauteur = vehicle.location.global_relative_frame.alt
        if hauteur is None:
            print('Altitude indisponible pendant le décollage.'); return False
        if hauteur >= altitude * 0.95:
            print('Altitude de décollage atteinte : {:.1f} m'.format(hauteur)); return True
        time.sleep(0.5)
    print('Altitude cible non atteinte dans le délai prévu.'); return False
def passer_porte(vehicle, porte, altitude, vitesse, depart, rayon=None):
    nom, lat, lon = porte; rayon = rayon if rayon is not None else max(5.0, vitesse * 0.8); ici = vehicle.location.global_relative_frame
    if ici.lat is None or ici.lon is None:
        print('Position GPS indisponible.'); return 'mode'
    distance_initiale = distance(ici.lat, ici.lon, lat, lon)
    limite = time.time() + max(30.0, distance_initiale / vitesse * 3.0 + 30.0)
    debut_mesure = time.time()
    vitesse_max = 0.0
    somme_vitesses = 0.0
    nombre_mesures = 0
    derniere_affichage = 0
    vehicle.simple_goto(LocationGlobalRelative(lat, lon, altitude), groundspeed=vitesse)
    while True:
        if vehicle.mode.name != 'GUIDED':
            return 'mode'
        ici = vehicle.location.global_relative_frame
        if ici.lat is None or ici.lon is None:
            return 'mode'
        reste = distance(ici.lat, ici.lon, lat, lon); vitesse_mesuree = vehicle.groundspeed or 0.0; vitesse_max = max(vitesse_max, vitesse_mesuree); somme_vitesses += vitesse_mesuree; nombre_mesures += 1
        if time.time() - derniere_affichage >= 2:
            print('  Vitesse actuelle : {:.1f} m/s | Vitesse maximale : {:.1f} m/s'.format(vitesse_mesuree, vitesse_max)); derniere_affichage = time.time()
        if reste <= rayon:
            duree_mesure = time.time() - debut_mesure; vitesse_moyenne = somme_vitesses / nombre_mesures if nombre_mesures > 0 else 0.0
            print('\n  Porte {:<22} approchée ; reste {:.1f} m'.format(nom[:22], reste))
            print('  Vitesse maximale : {:.1f} m/s'.format(vitesse_max))
            print('  Vitesse moyenne  : {:.1f} m/s'.format(vitesse_moyenne))
            print('  Durée du trajet  : {:.1f} secondes'.format(duree_mesure))
            return 'ok'
        retour = distance(ici.lat, ici.lon, depart[0], depart[1]); niveau = vehicle.battery.level
        if niveau is None:
            print('Télémétrie batterie indisponible.'); return 'batterie'
        seuil = batterie_pour(vehicle, retour, altitude, VITESSE_RETOUR)
        if niveau <= seuil:
            return 'batterie'
        if time.time() > limite:
            return 'timeout'
        time.sleep(0.2)
def retour_et_atterrissage(vehicle, depart, altitude):
    print('\n--- RETOUR AU POINT DE DÉPART (SITL) ---')
    if not changer_mode(vehicle, 'RTL'):
        print('ATTENTION : mode RTL non confirmé dans le simulateur.'); return False
    debut = time.time()
    while time.time() - debut < 180:
        if not vehicle.armed:
            print('Véhicule désarmé : fin de la simulation.'); return True
        time.sleep(1)
    print("Délai dépassé : vérifiez l'état du véhicule dans Mission Planner."); return False
def main():
    vehicle = None; depart = None; altitude = None; verifier_connexion_locale(CONNEXION)
    try:
        print('Connexion au véhicule SITL :', CONNEXION); vehicle = connect(CONNEXION, wait_ready=False, timeout=DELAI_CONNEXION, heartbeat_timeout=30); print('Connexion établie.'); print('Mode actuel :', vehicle.mode.name)
        if not attendre_gps(vehicle):
            raise TimeoutError('Aucun fix GPS 3D reçu.')
        position = vehicle.location.global_relative_frame
        if position.lat is None or position.lon is None:
            raise RuntimeError('Position GPS de départ indisponible.')
        depart = (float(position.lat), float(position.lon))
        altitude = demander_nombre('Altitude de simulation (m) : ', 5, ALTITUDE_MAX)
        vitesse = demander_nombre('Vitesse demandée (m/s) : ', 1, VITESSE_MAX)
        tours = demander_nombre('Nombre de tours : ', 1, MAX_TOURS, entier=True)
        portes = saisir_portes()
        altitude = preparer_circuit(vehicle, depart, portes, tours, altitude, vitesse)
        if altitude is None:
            print('Scénario annulé ou non validé.'); return
        if vehicle.armed:
            print('Le véhicule est déjà armé : arrêt par sécurité.'); return
        print('\nDébut de la séquence de simulation.')
        if not decoller(vehicle, altitude):
            print('Décollage non confirmé.')
            if vehicle.armed:
                retour_et_atterrissage(vehicle, depart, altitude)
            return
        resultat = passer_porte(vehicle, portes[0], altitude, vitesse, depart)
        if resultat != 'ok':
            print('Déplacement initial interrompu :', resultat); retour_et_atterrissage(vehicle, depart, altitude); return
        print('\n=== DÉBUT DU CHRONOMÉTRAGE ==='); temps_tours = []; debut_course = time.time(); abandon = None
        for numero_tour in range(1, tours + 1):
            debut_tour = time.time()
            for porte in portes[1:] + [portes[0]]:
                abandon = passer_porte(vehicle, porte, altitude, vitesse, depart)
                if abandon != 'ok':
                    break
            if abandon != 'ok':
                print('Arrêt au tour {} : {}'.format(numero_tour, abandon)); break
            duree_tour = time.time() - debut_tour; temps_tours.append(duree_tour); print('Tour {} : {}'.format(numero_tour, chrono(duree_tour)))
        print('\n=== RÉSULTATS ===')
        for numero, duree in enumerate(temps_tours, 1):
            meilleur = ' <- meilleur temps' if duree == min(temps_tours) else ''; print('Tour {} : {}{}'.format(numero, chrono(duree), meilleur))
        print('Temps total : {}'.format(chrono(time.time() - debut_course))); statut = 'terminée' if abandon == 'ok' and len(temps_tours) == tours else 'interrompue : {}'.format(abandon)
        with JOURNAL.open('a', encoding='utf-8') as fichier:
            fichier.write('{} | COURSE {}/{} tour(s) | {} | {}\n'.format(datetime.now().strftime('%Y-%m-%d %H:%M:%S'), len(temps_tours), tours, ', '.join((chrono(s) for s in temps_tours)), statut))
        retour_et_atterrissage(vehicle, depart, altitude)
    except KeyboardInterrupt:
        print("\nInterruption demandée par l'utilisateur.")
        if vehicle is not None and vehicle.armed:
            print("Demande de retour et d'atterrissage dans le SITL."); retour_et_atterrissage(vehicle, depart, altitude)
    finally:
        if vehicle is not None:
            try:
                vehicle.close(); print('Connexion DroneKit fermée.')
            except Exception as erreur_fermeture:
                print('Erreur pendant la fermeture :', erreur_fermeture)
if __name__ == '__main__':
    main()
    