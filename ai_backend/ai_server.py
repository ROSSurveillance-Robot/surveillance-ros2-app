import os, re, json
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware

app = FastAPI(title="Groq AI Commander")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])

@app.post("/ai")
async def ai_command(data: dict):
    query = data.get("query", "").strip()
    api_key = os.getenv("GROQ_API_KEY", "")

    if api_key:
        try:
            from groq import Groq
            client = Groq(api_key=api_key)
            prompt = (
                "You control a ROS2 Surveillance Robot Dashboard. Convert the user command into JSON with keys: "
                "screen (one of: ros_launcher, ros_camera, ros_map, activity_records), "
                "action (navigate or goal), x (float), y (float), reply (short confirmation). "
                f"User command: {query}"
            )
            resp = client.chat.completions.create(
                model="llama-3.3-70b-versatile",
                messages=[{"role": "user", "content": prompt}],
                response_format={"type": "json_object"}
            )
            parsed = json.loads(resp.choices.message.content)
            return {
                "success": True,
                "screen": parsed.get("screen", "ros_map"),
                "action": parsed.get("action", "navigate"),
                "fields": {"x": float(parsed.get("x", 0.0)), "y": float(parsed.get("y", 0.0))},
                "reply": parsed.get("reply", "Command executed")
            }
        except Exception:
            pass

    q = query.lower()
    nums = re.findall(r"-?\d+\.?\d*", q)
    if any(w in q for w in ["go", "move", "navigate", "send", "person"]) and len(nums) >= 2:
        return {"success": True, "screen": "ros_map", "action": "goal", "fields": {"x": float(nums), "y": float(nums)}, "reply": f"Dispatching TurtleBot3 to ({nums}, {nums})"}
    if "person" in q:
        return {"success": True, "screen": "ros_map", "action": "goal", "fields": {"x": 1.8, "y": 0.0}, "reply": "Moving robot toward detected person (1.8, 0.0)"}
    screen = "ros_launcher"
    if "camera" in q or "yolo" in q or "video" in q: screen = "ros_camera"
    elif "map" in q or "nav" in q: screen = "ros_map"
    elif "record" in q or "log" in q or "db" in q or "database" in q: screen = "activity_records"
    return {"success": True, "screen": screen, "action": "navigate", "fields": {}, "reply": f"Switched to {screen}"}
