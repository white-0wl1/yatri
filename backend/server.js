const mqtt = require('mqtt');
const express = require('express');
const cors = require('cors');

const app = express();
const PORT = 3000;

// Enable CORS and JSON parsing
app.use(cors());
app.use(express.json());

// Store latest sensor data
let sensorData = [];

// Connect to MQTT broker
const mqttClient = mqtt.connect('mqtt://broker.hivemq.com:1883');

mqttClient.on('connect', () => {
  console.log('✓ Connected to MQTT broker');

  // Subscribe to ESP32 topics
  mqttClient.subscribe('yatri/json', (err) => {
    if (err) {
      console.error('Failed to subscribe:', err);
    } else {
      console.log('✓ Subscribed to: yatri/json');
    }
  });
});

// Handle incoming MQTT messages
mqttClient.on('message', (topic, message) => {
  try {
    const data = JSON.parse(message.toString());
    const timestamp = new Date().toISOString();

    console.log(`\n📨 Message received on ${topic}:`);
    console.log(JSON.stringify(data, null, 2));

    // Store data with timestamp
    const record = {
      timestamp,
      topic,
      ...data
    };

    sensorData.push(record);

    // Keep only last 100 records in memory
    if (sensorData.length > 100) {
      sensorData.shift();
    }

  } catch (error) {
    console.error('Error parsing message:', error);
  }
});

mqttClient.on('error', (error) => {
  console.error('MQTT Error:', error);
});

// ===== REST API ENDPOINTS =====

// Get all sensor data
app.get('/api/data', (req, res) => {
  res.json({
    success: true,
    count: sensorData.length,
    data: sensorData
  });
});

// Get latest sensor reading
app.get('/api/latest', (req, res) => {
  if (sensorData.length === 0) {
    return res.json({ success: false, message: 'No data yet' });
  }
  res.json({
    success: true,
    data: sensorData[sensorData.length - 1]
  });
});

// Publish command to ESP32
app.post('/api/command', (req, res) => {
  const { command, message } = req.body;

  if (!message) {
    return res.status(400).json({ error: 'Message required' });
  }

  mqttClient.publish('yatri/command', message, (err) => {
    if (err) {
      console.error('Publish error:', err);
      return res.status(500).json({ error: 'Failed to publish' });
    }
    console.log(`✓ Published to yatri/command: ${message}`);
    res.json({ success: true, message: 'Command sent' });
  });
});

// Get stats
app.get('/api/stats', (req, res) => {
  if (sensorData.length === 0) {
    return res.json({ success: false, message: 'No data yet' });
  }

  const temps = sensorData.map(d => d.sensors?.temp).filter(t => t != null);
  const avgTemp = temps.length > 0 ? (temps.reduce((a, b) => a + b) / temps.length).toFixed(2) : 0;

  // Get latest GPS coordinates
  const latestGPS = sensorData[sensorData.length - 1].gps || {};

  res.json({
    success: true,
    totalReadings: sensorData.length,
    lastReading: sensorData[sensorData.length - 1],
    averageTemp: parseFloat(avgTemp),
    lastGPS: latestGPS
  });
});

// Start server
app.listen(PORT, () => {
  console.log(`\n🚀 Backend server running on http://localhost:${PORT}`);
  console.log('\nAvailable endpoints:');
  console.log(`  GET  http://localhost:${PORT}/api/data       - Get all data`);
  console.log(`  GET  http://localhost:${PORT}/api/latest     - Get latest reading`);
  console.log(`  GET  http://localhost:${PORT}/api/stats      - Get statistics`);
  console.log(`  POST http://localhost:${PORT}/api/command    - Send command to ESP32`);
  console.log('\nWaiting for ESP32 data...\n');
});
