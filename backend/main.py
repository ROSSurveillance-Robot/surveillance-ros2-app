from datetime import date
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
import psycopg2

app = FastAPI(title="Surveillance Analytics API")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])
DB_PASS = "postgres"

def get_conn():
    return psycopg2.connect(dbname="surveillance_db", user="postgres", password=DB_PASS, host="localhost", port="5432")

@app.post("/api/activities/log")
def log_activity(payload: dict):
    conn = get_conn()
    cur = conn.cursor()
    cur.execute("INSERT INTO buildings (building_name) SELECT 'Sector A' WHERE NOT EXISTS (SELECT 1 FROM buildings WHERE building_name='Sector A')")
    cur.execute("SELECT building_id FROM buildings WHERE building_name='Sector A' LIMIT 1")
    (b_id,) = cur.fetchone()
    cur.execute("INSERT INTO videos (video_name, video_date, fps) SELECT 'ROS2_Live_Feed', %s, 15.0 WHERE NOT EXISTS (SELECT 1 FROM videos WHERE video_name='ROS2_Live_Feed')", (date.today(),))
    cur.execute("SELECT video_id FROM videos WHERE video_name='ROS2_Live_Feed' LIMIT 1")
    (v_id,) = cur.fetchone()
    cur.execute("INSERT INTO persons (video_id, tracker_id) SELECT %s, 1 WHERE NOT EXISTS (SELECT 1 FROM persons WHERE tracker_id=1)", (v_id,))
    cur.execute("SELECT person_id FROM persons WHERE tracker_id=1 LIMIT 1")
    (p_id,) = cur.fetchone()
    cur.execute(
        "INSERT INTO activities (person_id, building_id, activity_type, activity_date, start_time_sec, end_time_sec, duration_sec) VALUES (%s, %s, %s, %s, 0.0, %s, %s)",
        (p_id, b_id, payload.get("activity_type", "Staying"), date.today(), float(payload.get("duration_sec", 5.0)), float(payload.get("duration_sec", 5.0)))
    )
    conn.commit()
    cur.close()
    conn.close()
    return {"status": "logged", "activity_type": payload.get("activity_type", "Staying")}

@app.get("/api/activities/all")
def get_all():
    conn = get_conn()
    cur = conn.cursor()
    cur.execute("SELECT a.person_id, COALESCE(b.building_name, 'Sector A'), a.activity_type, a.duration_sec, a.activity_date FROM activities a LEFT JOIN buildings b ON a.building_id = b.building_id ORDER BY a.activity_id DESC LIMIT 100")
    rows = cur.fetchall()
    cur.close()
    conn.close()
    return [
        {
            "person_id": pid,
            "building_name": str(bname),
            "activity_type": str(atype),
            "duration_sec": float(dur or 0.0),
            "date": str(adate)
        }
        for (pid, bname, atype, dur, adate) in rows
    ]
