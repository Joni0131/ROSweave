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
        this.config.protocol = 'I2C';
        this.config.address = '0x68';
    }
    
    getConfigHtml() {
        return `
            ${super.getConfigHtml()}
            <div class="config-field">
                <label for="imu-protocol">Protocol:</label>
                <select id="imu-protocol">
                    <option value="I2C" ${this.config.protocol === 'I2C' ? 'selected' : ''}>I2C</option>
                    <option value="SPI" ${this.config.protocol === 'SPI' ? 'selected' : ''}>SPI</option>
                </select>
            </div>
            <div class="config-field" id="imu-address-field" style="${this.config.protocol === 'I2C' ? '' : 'display: none;'}">
                <label for="imu-address">I2C Address:</label>
                <input type="text" id="imu-address" value="${this.config.address}">
            </div>
            <div class="config-field" id="imu-i2c-pins" style="${this.config.protocol === 'I2C' ? '' : 'display: none;'}">
                <label>I2C Pins:</label>
                ${this.renderPinSelector('i2c')}
            </div>
            <div class="config-field" id="imu-spi-pins" style="${this.config.protocol === 'SPI' ? '' : 'display: none;'}">
                <label>SPI Pins:</label>
                ${this.renderPinSelector('spi')}
            </div>
        `;
    }
    
    renderPinSelector(capability) {
        const pins = this.pins.filter(p => p.capability === capability);
        
        if (pins.length > 0) {
            return pins.map(pin => `
                <div>
                    <span>${pin.name} (GPIO${pin.number})</span>
                    <button class="remove-pin" data-pin-number="${pin.number}">Remove</button>
                </div>
            `).join('');
        } else {
            return `<div>No pins selected. Please select pins from the ${capability.toUpperCase()} Pins list.</div>`;
        }
    }
    
    updateFromForm() {
        super.updateFromForm();
        this.config.protocol = document.getElementById('imu-protocol').value;
        if (this.config.protocol === 'I2C') {
            this.config.address = document.getElementById('imu-address').value;
        }
    }

    isCapabilityValid(capability) {
        // Validate based on the selected protocol
        if (this.config.protocol === 'I2C') {
            return capability === 'i2c';
        } else if (this.config.protocol === 'SPI') {
            return capability === 'spi';
        }
        return false;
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