import os
import sys
import traci
import katyu_kezelo
import kerulo
import utvonal_kezelo  # Az új, különálló útvonal modulod importálása
import manover_logger  # <-- ÚJ SOR
import json


# Munkamappa és fájlnevek megadása
munka_mappa = r"D:\BME KJK\7\Szakdolgozat\feladat"
config_file = os.path.join(munka_mappa, "sumo_config.sumocfg")
net_file = r"D:\BME KJK\7\Szakdolgozat\feladat\esztergom_terkep\kicsi.net.xml"
route_file = r"D:\BME KJK\7\Szakdolgozat\feladat\esztergom_terkep\kicsi.rou.xml"
gui_settings_file = os.path.join(munka_mappa, "config.xml")
pothole_file = os.path.join(munka_mappa, "potholes3.xml")

 
# Felsorolod az összes betölteni kívánt JSON fájlt
json_fajlok = [
    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\all_spline.json"),
#   os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom1.json"),
#   os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom5_1.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom2.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom4_1.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom4_2.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom4_3.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom5_1.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\esztergom5_2.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\vaskapu_le_1.json"),
#    os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\json_spline\vaskapu_le_2.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\esztergom2.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\esztergom4_1.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\esztergom4_2.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\esztergom4_3.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\esztergom5_1.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\esztergom5_2.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\vaskapu_le_1.json"),
#     os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\vaskapu_le_2.json"),
]

valos_utvonalak = []

for j_fajl in json_fajlok:
    if os.path.exists(j_fajl):
        with open(j_fajl, 'r', encoding='utf-8') as f:
            for elem in json.load(f):
                valos_utvonalak.append({
                    'id': elem['id'],
                    'file': os.path.join(munka_mappa, elem['file']),
                    'color': tuple(elem['color'])
                })
        print(f"Betöltve: {os.path.basename(j_fajl)}")
    else:
        print(f"Figyelem, hiányzik: {j_fajl}")

print(f"Összesen {len(valos_utvonalak)} db útvonal készen áll a TraCI kirajzolásra!")


# --- Útvonalak definiálása egy listában ---
valos_utvonalak_1 = [
    {
        'id': 'all', 
        'file': os.path.join(munka_mappa, r"Matlab_adatok\csv\Position\all.csv"), 
        'color': (255, 255, 255, 255)    # 11. Fehér
    },
    # {
    #     'id': 'all', 
    #     'file': os.path.join(munka_mappa, r"Matlab_adatok\csv\Fused\nagy\all_fused_trajectory_masolata.csv"), 
    #     'color': (255, 255, 0, 255)    # 11. Fehér
    # }
]

#potholes = katyu_kezelo.load_potholes(pothole_file)

ssm_file = os.path.join(munka_mappa, "ssm_eredmenyek.xml")

# 1. Konfigurációs fájl (sumo_config.sumocfg) generálása

# config_tartalom = f"""<?xml version="1.0" encoding="UTF-8"?>
# <configuration>
#     <input>
#         <net-file value="{net_file}"/>
#         <route-files value="{route_file}"/>
#     </input>
#     <processing>
#         <device.ssm.probability value="1.0"/>
#         <device.ssm.measures value="TTC DRAC PET"/>
#         <device.ssm.thresholds value="3.0 3.0 2.0"/>
#         <device.ssm.file value="{ssm_file}"/>
#     </processing>
#     <gui_only>
#         <gui-settings-file value="{gui_settings_file}"/>
#     </gui_only>
#     <time>
#         <begin value="0"/>
#         <end value="1000000"/>
#         <step-length value="0.1"/>
#     </time>
# </configuration>
# """


config_tartalom = f"""<?xml version="1.0" encoding="UTF-8"?>
<configuration>
    <input>
        <net-file value="{net_file}"/>
        <route-files value="{route_file}"/>
    </input>
    <gui_only>
        <gui-settings-file value="{gui_settings_file}"/>
    </gui_only>
    <time>
        <begin value="0"/>
        <end value="2000"/>
        <step-length value="0.1"/>
    </time>
</configuration>
"""

with open(config_file, "w", encoding="utf-8") as f:
    f.write(config_tartalom)
print(f"Konfigurációs fájl létrehozva: {config_file}")

# 2. SUMO_HOME környezeti változó ellenőrzése a TraCI futtatásához
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Hiba: Kérlek állítsd be a SUMO_HOME környezeti változót a Windowsban!")

# 3. TraCI indítása és a szimuláció vezérlése
sumoCmd = [
    "sumo-gui",
    "-c", config_file,
    "--gui-settings-file", gui_settings_file,
    "--lateral-resolution", "0.8",
    "--delay", "100"
]
traci.start(sumoCmd)

# --- Kirajzolások a szimuláció indulásakor a két külön modulból ---
potholes = katyu_kezelo.load_potholes(pothole_file)             #A TraCI indítása UTÁN töltjük be a kátyúkat, hogy működjön a convertGeo
katyu_kezelo.draw_potholes(potholes)
katyu_kezelo.assign_potholes_to_lanes(potholes)
#utvonal_kezelo.draw_routes(valos_utvonalak)
utvonal_kezelo.draw_routes(valos_utvonalak_1)
splines = kerulo.load_splines(valos_utvonalak)
ref_cache = os.path.join(munka_mappa, "katyu_referenciak.json")
kerulo.prepare_pothole_avoidance_plans(potholes, splines, ref_cache_file=ref_cache)


# Ebbe a listába mentjük el azokat az autókat, amiket már átszíneztél
beallitott_autok = []

step = 0
while step < 100000:
    traci.simulationStep()
    
    # Aktuális járművek lekérdezése a hálózaton
    vehicles = traci.vehicle.getIDList()
    # if vehicles:
    #     # Kiválasztjuk az első autót a listából
    #     veh_id = vehicles[0] 
        
    #     # Csak akkor állítjuk be a színt és a sebességet, ha ez még nem történt meg
    #     if veh_id not in beallitott_autok:
    #         # Érdemes picit nagyobb sebességet adni (pl. 5.0 vagy 8.0 m/s), hogy tudjon sávot váltani!
    #         traci.vehicle.setSpeed(veh_id, 13.0) 
    #         traci.vehicle.setColor(veh_id, (255, 0, 0, 255))
            
    #         # Megjegyezzük, hogy ezt az autót már beállítottuk
    #         beallitott_autok.append(veh_id)

    # Kátyúk folyamatos figyelése az összes autóra
    #katyu_kezelo.check_and_avoid_potholes(potholes)    
    #katyu_kezelo.check_and_stop_at_potholes(potholes)
    kerulo.check_and_avoid_with_spline(potholes)
    #kerulo_regi.check_and_avoid_with_spline(potholes, splines)
    manover_logger.log_step(potholes, kerulo.elkerulo_autok)

    step += 1

manover_logger.flush_all()  # <-- ÚJ SOR: félbehagyott naplók mentése
traci.close()

# # --- OPCIONÁLIS: Automatikus grafikonrajzolás a szimuláció végén ---
# import glob
# from plot_manover import plot_maneuver_csv

# for csv_fajl in sorted(glob.glob(os.path.join(munka_mappa, "manover_logok", "*.csv"))):
#     plot_maneuver_csv(csv_fajl)