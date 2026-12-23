// Force-included before main.c in the firmware test. Defining SECRETS_H makes
// config/secrets.h a no-op, so the test does not depend on local settings.
#pragma once
#define SECRETS_H
#define MQTT_BROKER_HOST "broker.test"
#define MQTT_BROKER_PORT 8883
#define MQTT_BROKER_CA_CERT_PEM "test"
#define HA_DISCOVERY_PREFIX "homeassistant"
#define DEVICE_NAME "Test Presence"
#define DEVICE_LOCATION "Test"
