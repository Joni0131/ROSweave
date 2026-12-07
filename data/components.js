// Escape values that are interpolated into innerHTML. Component and pin names
// are normalised, but configuration values can also come from a JSON file that
// was uploaded to the device, so they must not be treated as trusted markup.
function escapeHtml(value) {
    return String(value ?? '').replace(/[&<>"']/g, ch => ({
        '&': '&amp;',
        '<': '&lt;',
        '>': '&gt;',
        '"': '&quot;',
        "'": '&#39;'
    }[ch]));
}

class Component {
    constructor(type, name) {
        this.type = Component.normalizeName(type);
        this.name = Component.normalizeName(name || `${type}_${Math.floor(Math.random() * 1000)}`);
        this.pins = [];
        this.config = {};
        this.config.topicUpdateInterval = 1000; // Default update interval in ms
    }

    static normalizeName(value) {
        return String(value).trim().replace(/[^A-Za-z0-9_]/g, '_').slice(0, 64);
    }
    
    addPin(pinNumber, pinName, capability) {
        // Validate pin capability
        if (!this.isCapabilityValid(capability)) {
            alert(`Error: Cannot add pin "${pinName}" (GPIO${pinNumber}) with capability "${capability}" to component type "${this.type}".`);
            return;
        }
        this.pins.push({
            number: pinNumber,
            name: Component.normalizeName(pinName || `GPIO${pinNumber}`),
            capability: capability
        });
        usePin(pinNumber, capability); // Pass capability to handle protocol-specific logic
        
        // Add visual highlighting for the pin type
        const pinElement = document.createElement('span');
        pinElement.className = `pin-indicator pin-${capability}`;
        pinElement.dataset.pinType = capability;
        if (pinColorScheme[capability]) {
            pinElement.style.backgroundColor = pinColorScheme[capability];
        }
        this.pinIndicators = this.pinIndicators || [];
        this.pinIndicators.push(pinElement);
    }

    isCapabilityValid(capability) {
        // Override in subclasses to define valid capabilities
        return true;
    }
    
    removePin(pinNumber) {
        this.pins = this.pins.filter(pin => pin.number !== pinNumber);
        releasePin(pinNumber);
    }
    
    // Get configuration HTML for this component type
    getConfigHtml() {
        return `
            <div class="config-field">
                <label for="component-name">Component Name:</label>
                <input type="text" id="component-name" value="${escapeHtml(this.name)}">
            </div>
            <div class="config-field">
                <label for="topic-update-interval">Topic Update Interval (ms):</label>
                <input type="text" id="topic-update-interval" value="${escapeHtml(this.config.topicUpdateInterval)}">
            </div>
        `;
    }
    
    // Update component from config form
    updateFromForm() {
        this.name = Component.normalizeName(document.getElementById('component-name').value);
        this.config.topicUpdateInterval = parseInt(document.getElementById('topic-update-interval').value, 10) || 1000;
    }
    
    // Get JSON representation
    toJSON() {
        return {
            type: this.type,
            name: this.name,
            pins: this.pins.map(pin => ({
                number: pin.number,
                name: pin.name,
                capability: pin.capability
            })),
            config: this.config
        };
    }
}

class ServoComponent extends Component {
    constructor(name) {
        super('Servo', name);
        this.config.type = 'SG90_180'; // Default type
    }
    
    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label for="servo-type">Servo Type:</label>
                <select id="servo-type">
                    <option value="SG90_180" ${this.config.type === 'SG90_180' ? 'selected' : ''}>SG90_180 (180°)</option>
                    <option value="SG90_360" ${this.config.type === 'SG90_360' ? 'selected' : ''}>SG90_360 (360°)</option>
                </select>
            </div>
            <div class="config-field">
                <label for="servo-joint-name">Joint Name (sensor_msgs/JointState):</label>
                <input type="text" id="servo-joint-name" value="${escapeHtml(this.config.jointName || '')}" placeholder="e.g. front_left_steer_joint">
            </div>
            <div class="config-field">
                <label for="servo-frame-id">Frame ID:</label>
                <input type="text" id="servo-frame-id" value="${escapeHtml(this.config.frameId || 'base_link')}">
            </div>
            <div class="config-field">
                <label for="servo-max-speed">Max Speed (rad/s, SG90_360 only):</label>
                <input type="text" id="servo-max-speed" value="${escapeHtml(this.config.maxSpeed ?? 1.0)}">
            </div>
            <div class="config-field">
                <label>PWM Pin:</label>
                ${this.renderPinSelector('pwm')}
            </div>
        `;
    }
    
    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);
        
        if (pin) {
            return `
                <div>
                    <span>${escapeHtml(pin.name)} (GPIO${escapeHtml(pin.number)})</span>
                    <button class="remove-pin" data-pin-number="${escapeHtml(pin.number)}">Remove</button>
                </div>
            `;
        } else {
            return '<div>No pin selected. Please select a pin from the PWM Pins list.</div>';
        }
    }
    
    updateFromForm() {
        super.updateFromForm();
        this.config.type = document.getElementById('servo-type').value;

        const jointName = Component.normalizeName(document.getElementById('servo-joint-name').value);
        if (jointName) {
            this.config.jointName = jointName;
        } else {
            delete this.config.jointName;
        }

        this.config.frameId = Component.normalizeName(document.getElementById('servo-frame-id').value || 'base_link');
        const maxSpeed = parseFloat(document.getElementById('servo-max-speed').value);
        this.config.maxSpeed = Number.isFinite(maxSpeed) && maxSpeed > 0 ? maxSpeed : 1.0;
    }

    isCapabilityValid(capability) {
        return capability === 'pwm';
    }
}

class IMUComponent extends Component {
    constructor(name) {
        super('IMU', name);
        // MPU-9250 / GY-9250 over I2C. The update interval drives both the
        // Imu and the optional MagneticField publish timers; 20 ms (50 Hz)
        // is a good default for sensor fusion over Wi-Fi.
        this.config.topicUpdateInterval = 20;
        this.config.frameId = 'imu_link';
        this.config.address = '0x68';
        this.config.gyroRangeDps = 250;
        this.config.accelRangeG = 2;
        this.config.publishMagnetometer = true;
        this.config.dlpfCfg = 2; // 92 Hz
        // Datasheet white-noise densities used for the covariance model
        // (PS-MPU-9250A-01). The magnetometer has no published density, so
        // 1 uT RMS is a conservative placeholder.
        this.config.gyroNoiseDpsSqrtHz = 0.01;
        this.config.accelNoiseUgSqrtHz = 300;
        this.config.magNoiseUtRms = 1.0;
    }

    // I2C pins come from the shared I2C list; assign roles so a saved
    // configuration keeps SDA/SCL even if the order changes.
    addPin(pinNumber, pinName, capability) {
        if (this.pins.length >= 2) {
            alert('The IMU requires exactly one SDA pin and one SCL pin.');
            return;
        }

        let role = (capability === 'sda' || capability === 'scl') ? capability : null;
        if (!role && typeof pinName === 'string') {
            const upper = pinName.toUpperCase();
            if (upper.includes('SDA')) {
                role = 'sda';
            } else if (upper.includes('SCL')) {
                role = 'scl';
            }
        }
        if (role && this.pins.some(p => p.capability === role)) {
            role = null;
        }
        if (!role) {
            const hasSda = this.pins.some(p => p.capability === 'sda');
            const hasScl = this.pins.some(p => p.capability === 'scl');
            if (!hasSda) {
                role = 'sda';
            } else if (!hasScl) {
                role = 'scl';
            } else {
                alert('The IMU already has an SDA and an SCL pin.');
                return;
            }
        }
        super.addPin(pinNumber, pinName, role);
    }

    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label for="imu-address">I2C Address:</label>
                <input type="text" id="imu-address" value="${escapeHtml(this.config.address)}" placeholder="0x68">
            </div>
            <div class="config-field">
                <label for="imu-frame-id">Frame ID:</label>
                <input type="text" id="imu-frame-id" value="${escapeHtml(this.config.frameId || 'imu_link')}">
            </div>
            <div class="config-field">
                <label for="imu-gyro-range">Gyro Range (dps):</label>
                <select id="imu-gyro-range">
                    <option value="250" ${String(this.config.gyroRangeDps ?? 250) === '250' ? 'selected' : ''}>±250</option>
                    <option value="500" ${String(this.config.gyroRangeDps ?? 250) === '500' ? 'selected' : ''}>±500</option>
                    <option value="1000" ${String(this.config.gyroRangeDps ?? 250) === '1000' ? 'selected' : ''}>±1000</option>
                    <option value="2000" ${String(this.config.gyroRangeDps ?? 250) === '2000' ? 'selected' : ''}>±2000</option>
                </select>
            </div>
            <div class="config-field">
                <label for="imu-accel-range">Accelerometer Range (g):</label>
                <select id="imu-accel-range">
                    <option value="2" ${String(this.config.accelRangeG ?? 2) === '2' ? 'selected' : ''}>±2</option>
                    <option value="4" ${String(this.config.accelRangeG ?? 2) === '4' ? 'selected' : ''}>±4</option>
                    <option value="8" ${String(this.config.accelRangeG ?? 2) === '8' ? 'selected' : ''}>±8</option>
                    <option value="16" ${String(this.config.accelRangeG ?? 2) === '16' ? 'selected' : ''}>±16</option>
                </select>
            </div>
            <div class="config-field">
                <label for="imu-dlpf">DLPF Bandwidth:</label>
                <select id="imu-dlpf">
                    <option value="0" ${String(this.config.dlpfCfg ?? 2) === '0' ? 'selected' : ''}>250 Hz</option>
                    <option value="1" ${String(this.config.dlpfCfg ?? 2) === '1' ? 'selected' : ''}>184 Hz</option>
                    <option value="2" ${String(this.config.dlpfCfg ?? 2) === '2' ? 'selected' : ''}>92 Hz (default)</option>
                    <option value="3" ${String(this.config.dlpfCfg ?? 2) === '3' ? 'selected' : ''}>41 Hz</option>
                    <option value="4" ${String(this.config.dlpfCfg ?? 2) === '4' ? 'selected' : ''}>20 Hz</option>
                    <option value="5" ${String(this.config.dlpfCfg ?? 2) === '5' ? 'selected' : ''}>10 Hz</option>
                    <option value="6" ${String(this.config.dlpfCfg ?? 2) === '6' ? 'selected' : ''}>5 Hz</option>
                </select>
            </div>
            <div class="config-field">
                <label>
                    <input type="checkbox" id="imu-magnetometer" ${this.config.publishMagnetometer !== false ? 'checked' : ''}>
                    Publish magnetometer (sensor_msgs/MagneticField on &lt;name&gt;_mag)
                </label>
            </div>
            <div class="config-field">
                <label for="imu-gyro-noise">Gyro Noise Density (deg/s/√Hz):</label>
                <input type="text" id="imu-gyro-noise" value="${escapeHtml(this.config.gyroNoiseDpsSqrtHz ?? 0.01)}">
            </div>
            <div class="config-field">
                <label for="imu-accel-noise">Accel Noise Density (µg/√Hz):</label>
                <input type="text" id="imu-accel-noise" value="${escapeHtml(this.config.accelNoiseUgSqrtHz ?? 300)}">
            </div>
            <div class="config-field">
                <label for="imu-mag-noise">Mag Noise (µT RMS):</label>
                <input type="text" id="imu-mag-noise" value="${escapeHtml(this.config.magNoiseUtRms ?? 1.0)}">
            </div>
            <div class="config-field">
                <label>SDA Pin:</label>
                ${this.renderPinSelector('sda')}
            </div>
            <div class="config-field">
                <label>SCL Pin:</label>
                ${this.renderPinSelector('scl')}
            </div>
        `;
    }

    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);

        if (pin) {
            return `
                <div>
                    <span>${escapeHtml(pin.name)} (GPIO${escapeHtml(pin.number)})</span>
                    <button class="remove-pin" data-pin-number="${escapeHtml(pin.number)}">Remove</button>
                </div>
            `;
        } else {
            return '<div>No pin selected. Please select a pin from the I2C Pins list.</div>';
        }
    }

    updateFromForm() {
        super.updateFromForm();

        this.config.frameId = Component.normalizeName(document.getElementById('imu-frame-id').value || 'imu_link');

        // Accept "0x68", "104" or leave the default; the firmware parses both.
        const address = document.getElementById('imu-address').value.trim();
        this.config.address = /^0[xX][0-9a-fA-F]{1,2}$|^[0-9]{1,3}$/.test(address) ? address : '0x68';

        const gyroRange = parseInt(document.getElementById('imu-gyro-range').value, 10);
        this.config.gyroRangeDps = [250, 500, 1000, 2000].includes(gyroRange) ? gyroRange : 250;

        const accelRange = parseInt(document.getElementById('imu-accel-range').value, 10);
        this.config.accelRangeG = [2, 4, 8, 16].includes(accelRange) ? accelRange : 2;

        const dlpf = parseInt(document.getElementById('imu-dlpf').value, 10);
        this.config.dlpfCfg = Number.isInteger(dlpf) && dlpf >= 0 && dlpf <= 6 ? dlpf : 2;

        this.config.publishMagnetometer = document.getElementById('imu-magnetometer').checked;

        const gyroNoise = parseFloat(document.getElementById('imu-gyro-noise').value);
        this.config.gyroNoiseDpsSqrtHz = Number.isFinite(gyroNoise) && gyroNoise > 0 ? gyroNoise : 0.01;

        const accelNoise = parseFloat(document.getElementById('imu-accel-noise').value);
        this.config.accelNoiseUgSqrtHz = Number.isFinite(accelNoise) && accelNoise > 0 ? accelNoise : 300;

        const magNoise = parseFloat(document.getElementById('imu-mag-noise').value);
        this.config.magNoiseUtRms = Number.isFinite(magNoise) && magNoise > 0 ? magNoise : 1.0;
    }

    isCapabilityValid(capability) {
        return capability === 'i2c' || capability === 'sda' || capability === 'scl';
    }
}

class LEDComponent extends Component {
    constructor(name) {
        super('LED', name);
    }
    
    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label>GPIO Pin:</label>
                ${this.renderPinSelector('gpio')}
            </div>
        `;
    }
    
    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);
        
        if (pin) {
            return `
                <div>
                    <span>${pin.name} (GPIO${pin.number})</span>
                    <button class="remove-pin" data-pin-number="${pin.number}">Remove</button>
                </div>
            `;
        } else {
            return '<div>No pin selected. Please select a pin from the GPIO Pins list.</div>';
        }
    }

    isCapabilityValid(capability) {
        return capability === 'gpio';
    }
}

class ButtonComponent extends Component {
    constructor(name) {
        super('Button', name);
        this.config.pullup = true;
    }
    
    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label for="button-pullup">Pull-up Resistor:</label>
                <select id="button-pullup">
                    <option value="true" ${this.config.pullup ? 'selected' : ''}>Enabled</option>
                    <option value="false" ${!this.config.pullup ? 'selected' : ''}>Disabled</option>
                </select>
            </div>
            <div class="config-field">
                <label>GPIO Pin:</label>
                ${this.renderPinSelector('gpio')}
            </div>
        `;
    }
    
    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);
        
        if (pin) {
            return `
                <div>
                    <span>${pin.name} (GPIO${pin.number})</span>
                    <button class="remove-pin" data-pin-number="${pin.number}">Remove</button>
                </div>
            `;
        } else {
            return '<div>No pin selected. Please select a pin from the GPIO Pins list.</div>';
        }
    }
    
    updateFromForm() {
        super.updateFromForm();
        this.config.pullup = document.getElementById('button-pullup').value === 'true';
    }

    isCapabilityValid(capability) {
        return capability === 'gpio';
    }
}

class SensorComponent extends Component {
    constructor(name) {
        super('Sensor', name);
        this.config.type = 'Analog';
    }
    
    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label for="sensor-type">Sensor Type:</label>
                <select id="sensor-type">
                    <option value="Analog" ${this.config.type === 'Analog' ? 'selected' : ''}>Analog</option>
                    <option value="Digital" ${this.config.type === 'Digital' ? 'selected' : ''}>Digital</option>
                </select>
            </div>
            <div class="config-field" id="sensor-analog-pins" style="${this.config.type === 'Analog' ? '' : 'display: none;'}">
                <label>ADC Pin:</label>
                ${this.renderPinSelector('adc')}
            </div>
            <div class="config-field" id="sensor-digital-pins" style="${this.config.type === 'Digital' ? '' : 'display: none;'}">
                <label>GPIO Pin:</label>
                ${this.renderPinSelector('gpio')}
            </div>
        `;
    }
    
    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);
        
        if (pin) {
            return `
                <div>
                    <span>${pin.name} (GPIO${pin.number})</span>
                    <button class="remove-pin" data-pin-number="${pin.number}">Remove</button>
                </div>
            `;
        } else {
            return `<div>No pin selected. Please select a pin from the ${capability.toUpperCase()} Pins list.</div>`;
        }
    }
    
    updateFromForm() {
        super.updateFromForm();
        this.config.type = document.getElementById('sensor-type').value;
    }

    isCapabilityValid(capability) {
        return capability === 'adc' || capability === 'gpio' || capability === 'adc1' || capability === 'adc2';
    }
}

class HC_SR04Component extends Component {
    constructor(name) {
        super('HC_SR04', name);
    }

    addPin(pinNumber, pinName, capability) {
        if (this.pins.length >= 2) {
            alert('HC-SR04 requires exactly one trigger pin and one echo pin.');
            return;
        }

        // Preserve an explicit role when a saved configuration is loaded.
        // Otherwise choose the role that is still missing instead of relying
        // on the insertion index, so removing the trigger pin and adding a new
        // one cannot produce two echo pins.
        let role = (capability === 'trigger' || capability === 'echo') ? capability : null;
        if (role && this.pins.some(p => p.capability === role)) {
            role = null;
        }
        if (!role) {
            const hasTrigger = this.pins.some(p => p.capability === 'trigger');
            const hasEcho = this.pins.some(p => p.capability === 'echo');
            if (!hasTrigger) {
                role = 'trigger';
            } else if (!hasEcho) {
                role = 'echo';
            } else {
                alert('HC-SR04 already has a trigger and an echo pin.');
                return;
            }
        }
        super.addPin(pinNumber, pinName, role);
    }

    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label>Trigger Pin:</label>
                ${this.renderPinSelector('trigger')}
            </div>
            <div class="config-field">
                <label>Echo Pin:</label>
                ${this.renderPinSelector('echo')}
            </div>
            <div class="config-field">
                <label for="hc-sr04-frame-id">Frame ID:</label>
                <input type="text" id="hc-sr04-frame-id" value="${escapeHtml(this.config.frameId || 'base_link')}">
            </div>
            <div class="config-field">
                <label for="hc-sr04-min-range">Min Range (m):</label>
                <input type="text" id="hc-sr04-min-range" value="${escapeHtml(this.config.minRange ?? 0.02)}">
            </div>
            <div class="config-field">
                <label for="hc-sr04-max-range">Max Range (m):</label>
                <input type="text" id="hc-sr04-max-range" value="${escapeHtml(this.config.maxRange ?? 4.0)}">
            </div>
            <div class="config-field">
                <label for="hc-sr04-variance">Variance (m^2):</label>
                <input type="text" id="hc-sr04-variance" value="${escapeHtml(this.config.variance ?? 0.01)}">
            </div>
            <div class="config-field">
                <label for="hc-sr04-fov">Field of View (deg):</label>
                <input type="text" id="hc-sr04-fov" value="${escapeHtml(this.config.fieldOfViewDeg ?? 30)}">
            </div>
        `;
    }
    
    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);
        
        if (pin) {
            return `
                <div>
                    <span>${escapeHtml(pin.name)} (GPIO${escapeHtml(pin.number)})</span>
                    <button class="remove-pin" data-pin-number="${escapeHtml(pin.number)}">Remove</button>
                </div>
            `;
        } else {
            return '<div>No pin selected. Please select a GPIO pin.</div>';
        }
    }

    updateFromForm() {
        super.updateFromForm();
        this.config.frameId = Component.normalizeName(document.getElementById('hc-sr04-frame-id').value || 'base_link');

        const minRange = parseFloat(document.getElementById('hc-sr04-min-range').value);
        const maxRange = parseFloat(document.getElementById('hc-sr04-max-range').value);
        const variance = parseFloat(document.getElementById('hc-sr04-variance').value);
        const fovDeg = parseFloat(document.getElementById('hc-sr04-fov').value);

        this.config.minRange = Number.isFinite(minRange) && minRange > 0 ? minRange : 0.02;
        this.config.maxRange = Number.isFinite(maxRange) && maxRange > this.config.minRange ? maxRange : 4.0;
        this.config.variance = Number.isFinite(variance) && variance >= 0 ? variance : 0.01;
        this.config.fieldOfViewDeg = Number.isFinite(fovDeg) && fovDeg > 0 ? fovDeg : 30;
        this.config.fieldOfView = this.config.fieldOfViewDeg * Math.PI / 180;
    }

    isCapabilityValid(capability) {
        return capability === 'trigger' || capability === 'echo';
    }
}

class N10Component extends Component {
    constructor(name) {
        super('N10', name);
        // The N10 publishes one LaserScan per revolution on a configurable
        // topic (default /scan) so several scanners can coexist. The drain
        // interval must stay short: at 230400 baud the device pushes ~16 kB/s
        // and the UART ring buffer only survives ~0.5 s of spin-loop stalls.
        this.config.topic = '/scan';
        this.config.topicUpdateInterval = 100;
        this.config.frameId = 'laser_link';
        this.config.bins = 360;
        this.config.rangeMin = 0.05;
        this.config.rangeMax = 12.0;
        this.config.uart = 1;
    }

    // GPIO0 (BOOT), 19/20 (USB D-/D+), 43/44 (UART0 console) and the
    // 45/46 strapping pins are unusable for a scanner UART; the firmware
    // rejects them too. Block them here so the mistake surfaces in the UI.
    static isReservedPin(pinNumber) {
        return [0, 19, 20, 43, 44, 45, 46].includes(Number(pinNumber));
    }

    addPin(pinNumber, pinName, capability) {
        if (this.pins.length >= 2) {
            alert('N10 requires exactly one RX pin and one TX pin.');
            return;
        }

        if (N10Component.isReservedPin(pinNumber)) {
            alert(`GPIO${pinNumber} cannot be used for the N10 (BOOT, USB or console pin).`);
            return;
        }

        // Preserve an explicit role when a saved configuration is loaded.
        // Otherwise infer it from the pin name (TXD1/RXD1) and finally fall
        // back to the role that is still missing (tx first, matching the
        // firmware's order-based fallback).
        let role = (capability === 'tx' || capability === 'rx') ? capability : null;
        if (!role && typeof pinName === 'string') {
            const upper = pinName.toUpperCase();
            if (upper.includes('TX')) {
                role = 'tx';
            } else if (upper.includes('RX')) {
                role = 'rx';
            }
        }
        if (role && this.pins.some(p => p.capability === role)) {
            role = null;
        }
        if (!role) {
            const hasTx = this.pins.some(p => p.capability === 'tx');
            const hasRx = this.pins.some(p => p.capability === 'rx');
            if (!hasTx) {
                role = 'tx';
            } else if (!hasRx) {
                role = 'rx';
            } else {
                alert('N10 already has a tx and an rx pin.');
                return;
            }
        }
        super.addPin(pinNumber, pinName, role);
    }

    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label for="n10-topic">Topic:</label>
                <input type="text" id="n10-topic" value="${escapeHtml(this.config.topic || '/scan')}" placeholder="/scan">
            </div>
            <div class="config-field">
                <label for="n10-frame-id">Frame ID:</label>
                <input type="text" id="n10-frame-id" value="${escapeHtml(this.config.frameId || 'laser_link')}">
            </div>
            <div class="config-field">
                <label for="n10-bins">Scan Bins (32-720):</label>
                <input type="text" id="n10-bins" value="${escapeHtml(this.config.bins ?? 360)}">
            </div>
            <div class="config-field">
                <label for="n10-range-min">Min Range (m):</label>
                <input type="text" id="n10-range-min" value="${escapeHtml(this.config.rangeMin ?? 0.05)}">
            </div>
            <div class="config-field">
                <label for="n10-range-max">Max Range (m):</label>
                <input type="text" id="n10-range-max" value="${escapeHtml(this.config.rangeMax ?? 12.0)}">
            </div>
            <div class="config-field">
                <label for="n10-uart">UART Instance:</label>
                <select id="n10-uart">
                    <option value="1" ${String(this.config.uart ?? 1) === '1' ? 'selected' : ''}>UART1 (e.g. GPIO17/18)</option>
                    <option value="2" ${String(this.config.uart ?? 1) === '2' ? 'selected' : ''}>UART2</option>
                </select>
            </div>
            <div class="config-field">
                <label>TX Pin (ESP32 transmits to lidar RX):</label>
                ${this.renderPinSelector('tx')}
            </div>
            <div class="config-field">
                <label>RX Pin (ESP32 receives from lidar TX):</label>
                ${this.renderPinSelector('rx')}
            </div>
        `;
    }

    renderPinSelector(capability) {
        const pin = this.pins.find(p => p.capability === capability);

        if (pin) {
            return `
                <div>
                    <span>${escapeHtml(pin.name)} (GPIO${escapeHtml(pin.number)})</span>
                    <button class="remove-pin" data-pin-number="${escapeHtml(pin.number)}">Remove</button>
                </div>
            `;
        } else {
            return '<div>No pin selected. Please select a pin from the UART Pins list.</div>';
        }
    }

    updateFromForm() {
        super.updateFromForm();

        // Topic names allow letters, digits, underscores and slashes; anything
        // else falls back to the default so a typo cannot break ROS.
        const topic = document.getElementById('n10-topic').value.trim();
        this.config.topic = /^\/?[A-Za-z0-9_]+(?:\/[A-Za-z0-9_]+)*$/.test(topic) ? topic : '/scan';

        this.config.frameId = Component.normalizeName(document.getElementById('n10-frame-id').value || 'laser_link');

        const bins = parseInt(document.getElementById('n10-bins').value, 10);
        this.config.bins = Number.isFinite(bins) && bins >= 32 && bins <= 720 ? bins : 360;

        const rangeMin = parseFloat(document.getElementById('n10-range-min').value);
        const rangeMax = parseFloat(document.getElementById('n10-range-max').value);
        this.config.rangeMin = Number.isFinite(rangeMin) && rangeMin >= 0 ? rangeMin : 0.05;
        this.config.rangeMax = Number.isFinite(rangeMax) && rangeMax > this.config.rangeMin && rangeMax <= 30
            ? rangeMax : 12.0;

        this.config.uart = document.getElementById('n10-uart').value === '2' ? 2 : 1;
    }

    isCapabilityValid(capability) {
        return capability === 'uart' || capability === 'tx' || capability === 'rx';
    }
}
    

/* @tweakable the component factory settings */
const componentFactory = {
    createComponent: function(type, name) {
        switch(type) {
            case 'Servo':
                return new ServoComponent(name);
            case 'IMU':
                return new IMUComponent(name);
            case 'LED':
                return new LEDComponent(name);
            case 'Button':
                return new ButtonComponent(name);
            case 'Sensor':
                return new SensorComponent(name);
            case 'HC_SR04':
                return new HC_SR04Component(name);
            case 'N10':
                return new N10Component(name);
            default:
                return new Component(type, name);
        }
    }
};