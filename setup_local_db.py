import psycopg2
DB_PASS = "postgres"  # Change this if your PostgreSQL password is different
conn = psycopg2.connect(dbname="postgres", user="postgres", password=DB_PASS, host="localhost", port="5432")
conn.autocommit = True
cur = conn.cursor()
cur.execute("SELECT 1 FROM pg_database WHERE datname = 'surveillance_db'")
if not cur.fetchone(): cur.execute("CREATE DATABASE surveillance_db")
cur.close(); conn.close()
conn = psycopg2.connect(dbname="surveillance_db", user="postgres", password=DB_PASS, host="localhost", port="5432")
cur = conn.cursor()
cur.execute('''
CREATE TABLE IF NOT EXISTS videos (video_id SERIAL PRIMARY KEY, video_name VARCHAR(255), video_date DATE, fps FLOAT);
CREATE TABLE IF NOT EXISTS buildings (building_id SERIAL PRIMARY KEY, building_name VARCHAR(255));
CREATE TABLE IF NOT EXISTS persons (person_id SERIAL PRIMARY KEY, video_id INT REFERENCES videos(video_id), tracker_id INT);
CREATE TABLE IF NOT EXISTS activities (activity_id SERIAL PRIMARY KEY, person_id INT REFERENCES persons(person_id), building_id INT REFERENCES buildings(building_id), activity_type VARCHAR(50), activity_date DATE, start_time_sec FLOAT, end_time_sec FLOAT, duration_sec FLOAT);
''')
conn.commit(); cur.close(); conn.close()
print("Database surveillance_db initialized!")
