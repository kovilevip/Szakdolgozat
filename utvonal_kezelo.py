import os
import pandas as pd
import traci

def draw_routes(routes):
    """Beolvassa a listában megadott CSV-ket és kék/zöld pontokként kirajzolja a szimulátorban."""
    for route in routes:
        csv_file = route['file']
        if not os.path.exists(csv_file):
            print(f"Hiba: Nem található a CSV fájl: {csv_file}")
            continue
            
        try:
            df = pd.read_csv(csv_file)
            
            # Oszlopnevek egységesítése a biztonság kedvéért
            if 'Latitude' not in df.columns and 'latitude' not in df.columns:
                 df.columns = ['Timestamp', 'Latitude', 'Longitude', 'Altitude', 'Speed', 'Course', 'Accuracy']
            df.columns = [col.lower() for col in df.columns]
            
            for index, row in df.iterrows():
                lat = row['latitude']
                lon = row['longitude']
                
                # WGS84 GPS átváltása a SUMO rendszerébe
                x, y = traci.simulation.convertGeo(lon, lat, fromGeo=True)
                
                traci.poi.add(
                    poiID=f"{route['id']}_{index}",
                    x=x,
                    y=y,
                    color=route['color'],
                    poiType="real_route",
                    layer=90
                )
            print(f"A(z) {route['id']} útvonal sikeresen kirajzolva.")
            
        except Exception as e:
            print(f"Hiba a(z) {route['id']} útvonal beolvasásakor: {e}")