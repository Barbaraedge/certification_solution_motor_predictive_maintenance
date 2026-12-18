# Barbara Certified Solution Builder: Motor Predictive Maintenance, lab files

Files for the lab of the Barbara certification course **Motor Predictive Maintenance**.
In the lab you monitor the condition of three motors on one Edge Node: vibration
and bearing temperature over Modbus, classification with ISO 10816, estimate of the
run hours to alarm in Node-RED, storage in Influxdb and a Grafana dashboard.

## Contents

| Folder | What it holds |
|---|---|
| `motor-simulator/` | The Motor Condition Simulator Docker application (`docker-compose.yml`, `imageSource/`, its App Config) |
| `app-configs/` | App Configs of the simulator, the Modbus Connector, the MQTT-Influxdb Ingester and Grafana (with the dashboard), and the Node-RED flow `node-red.json` |

The ZIP archive `motor-simulator.zip` to upload to the App Library is attached to each
[release](https://github.com/Barbaraedge/certification_solution_motor_predictive_maintenance/releases).
To build it yourself, zip `docker-compose.yml` and `imageSource/` of `motor-simulator/`.

## Architecture

```
Motor Condition Simulator (Modbus TCP :5020, units 1-3)
      | registers
Modbus Connector --acme/plant-a/packaging/line1/<motor>--> MQTT Broker (mqttbbr:8883)
Node-RED <-- readings ; --<motor>-health, maintenance--> MQTT Broker
MQTT-Influxdb Ingester --> Influxdb (bucket acme) --> Grafana (:13000)
```

Default credentials of the Marketplace applications: user `bbruser`, password
`bbrpassword`.

## License

Apache-2.0, see `LICENSE`.
