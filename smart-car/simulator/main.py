import flask

app = flask.Flask(__name__)
@app.route('/')
def index():
    return flask.send_file('./root.html'), 200

@app.route('/scanap')
def scanap():
    return flask.jsonify([
        {
            "ssid": "PFGWIFI",
            "rssi": -69
        },
        {
            "ssid": "ChinaNet-YFw7",
            "rssi": -83
        },
        {
            "ssid": "TP-LINK_3983",
            "rssi": -93
        },
        {
            "ssid": "小车WiFi",
            "rssi": -85
        }
    ]), 200

@app.route('/ota')
def ota():
    return flask.send_file('./ota.bin'), 200

app.run(host='0.0.0.0', port=8080)


