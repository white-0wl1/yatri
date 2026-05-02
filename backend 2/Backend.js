const express = require('express');
const mqtt = require('mqtt');
const cors = require('cors');

const app = express();
app.use(cors());
app.use(express.json());

// MQTT broker connection
const BROKER = 'mqtt://broker.hivemq.com:1883';
const TOPIC = 'yatri/sensors';

let latestData = null;
let dataHistory = [];

// Connect to MQTT broker
const client = mqtt.connect(BROKER);

client.on('connect', () => {
  console.log('✓ Connected to MQTT broker');
  client.subscribe(TOPIC, (err) => {
    if (!err) {
      console.log(`✓ Subscribed to topic: ${TOPIC}`);
    }
  });
});

// Receive messages from ESP32
client.on('message', (topic, message) => {
  try {
    const data = JSON.parse(message.toString());
    latestData = data;
    
    // Keep last 100 readings
    dataHistory.unshift(data);
    if (dataHistory.length > 100) {
      dataHistory.pop();
    }
    
    console.log(`[${new Date().toLocaleTimeString()}] ✓ Data received from ESP32`);
  } catch (err) {
    console.error('Error parsing MQTT message:', err);
  }
});

// API endpoint: Get latest data
app.get('/api/latest', (req, res) => {
  if (latestData) {
    res.json(latestData);
  } else {
    res.json({ message: 'Waiting for data from ESP32...' });
  }
});

// API endpoint: Get data history
app.get('/api/history', (req, res) => {
  res.json(dataHistory);
});

// API endpoint: Get current status
app.get('/api/status', (req, res) => {
  res.json({
    connected: latestData ? true : false,
    lastUpdate: latestData ? latestData.timestamp : null,
    dataPoints: dataHistory.length
  });
});

// Start server
const PORT = 3000;
app.listen(PORT, () => {
  console.log(`🚀 Server running on http://localhost:${PORT}`);
  console.log(`📡 Listening for data on topic: ${TOPIC}`);
});