from flask import Flask, request, jsonify
from generate import AlgorithmPathCurve

find_path = AlgorithmPathCurve()

app = Flask(__name__)

@app.post("/gen_path")
def gen_path():
    data = request.get_json()
    if data is None:
        return jsonify({"status": "error", "message": "no JSON received"}), 400

    source = data.get("source", None)
    target = data.get("target", None)
    
    
    response_unfinish_path, pairs_path, total_distance = (find_path.find_path_and_distance_robot(source, target))
    # print("response_unfinish_path", response_unfinish_path)

    return jsonify({
        "status": "ok",
        "message": "POST data received",
        "gen_path":response_unfinish_path
    }), 200

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=7000, debug=True)