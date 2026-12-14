#include "Configuration.h"

Configuration::Configuration(const char *node_name, int spintime_ms, int max_publishers, int max_services, int max_subscribers)
{
    this->node_name = node_name;
    this->spintime_ms = spintime_ms;
    this->max_publishers = max_publishers;
    this->max_services = max_services;
    this->max_subscribers = max_subscribers;
}

Configuration::~Configuration()
{
    delete publishers;
    delete services;
    delete subscribers;
}

void Configuration::createRos2Entities(const char *node_name)
{
    Serial.println("Creating ROS2 entities...");
    createAllocator();
    Serial.println("Allocator created.");
    createSupport();
    Serial.println("Support created.");
    createNode(node_name);
    Serial.println("Node created.");
    createPublishers();
    Serial.println("Publishers created.");
    createServices();
    Serial.println("Services created.");
    createSubscribers();
    Serial.println("Subscribers created.");
}

void Configuration::createNode(const char *node_name)
{
    RCCHECK(rclc_node_init_default(&(this->node), node_name, "", &(this->support)));
}

void Configuration::createSupport()
{
    // rclc_support_init() fails forever (RCCHECK -> error_loop()) when the
    // micro-ROS agent is not reachable, e.g. the ESP32 boots before the host
    // container. Wait for the agent instead of halting the firmware.
    while (rmw_uros_ping_agent(500, 1) != RMW_RET_OK)
    {
        Serial.println("Waiting for micro-ROS agent...");
        delay(500);
    }
    RCCHECK(rclc_support_init(&(this->support), 0, NULL, &(this->allocator)));
}

void Configuration::createAllocator()
{
    this->allocator = rcl_get_default_allocator();
}

void Configuration::createPublishers()
{
    this->publishers = new MicroRosPublishers(this->max_publishers, &(this->node), &(this->support), &(this->allocator), this->spintime_ms);
}

void Configuration::createServices()
{
    this->services = new MicroRosServices(this->max_services, &(this->node), &(this->support), &(this->allocator), this->spintime_ms);
}

void Configuration::createSubscribers()
{
    this->subscribers = new MicroRosSubscribers(this->max_subscribers, &(this->node), &(this->support), &(this->allocator), this->spintime_ms);
}

void Configuration::spin()
{
    if (!this->publishers || !this->services || !this->subscribers)
    {
        return;
    }
    // Each spin_some() already blocks up to spintime_ms waiting for work.
    // The extra delay(spintime_ms) that used to follow them added a full
    // period to every loop and pushed the cycle to ~400 ms, so the N10 UART
    // was drained only ~4x/s. Keep only a 1 ms yield so the Wi-Fi/IDF tasks
    // still get CPU even when every executor returns immediately.
    this->publishers->spinPub();
    this->services->spinSrv();
    this->subscribers->spinSub();
    delay(1);
}

void Configuration::configWifi(String ssid, String password, IPAddress ip, int port)
{
    set_microros_wifi_transports(ssid.begin(), password.begin(), ip, port);
    delay(2000);
}

bool Configuration::initSPIFFS()
{
    if (!SPIFFS.begin())
    {
        Serial.println("Failed to start SPIFFS.");
        return false;
    }

    Serial.println("SPIFFS started.");
    // The web UI keeps a backup while it swaps the active file. Accept either
    // file so a power loss between the two renames is recoverable at boot.
    if (!SPIFFS.exists("/config.json") && !SPIFFS.exists("/config.bak"))
    {
        Serial.println("Config not found (neither /config.json nor /config.bak).");
        return false;
    }

    Serial.println("Config found.");
    return true;
}

bool Configuration::setupHW()
{
    // Prepare the file system
    if (!initSPIFFS())
    {
        Serial.println("Failed to initialize SPIFFS.");
        return false;
    }else{
        Serial.println("Initilized SPIFFS");
    }

    // Load /config.json, falling back to /config.bak when the active file is
    // missing or unparseable. This closes the power-loss window between the
    // two renames performed by the web UI's atomic save.
    JsonDocument doc;
    bool configLoaded = false;
    const char *configPaths[] = {"/config.json", "/config.bak"};
    for (const char *path : configPaths)
    {
        if (!SPIFFS.exists(path))
        {
            continue;
        }

        File configFile = SPIFFS.open(path, "r");
        if (!configFile)
        {
            Serial.printf("Failed to open %s.\n", path);
            continue;
        }

        // Deserialize straight from the file stream: the old path allocated
        // a heap buffer the size of the file with no upper bound, and a
        // corrupted/large config could exhaust RAM during boot.
        DeserializationError error = deserializeJson(doc, configFile);
        configFile.close();
        if (!error)
        {
            Serial.printf("Loaded configuration from %s.\n", path);
            configLoaded = true;
            break;
        }

        Serial.printf("Failed to parse %s: %s\n", path, error.c_str());
        doc.clear();
    }
    if (!configLoaded)
    {
        Serial.println("No valid configuration file found.");
        return false;
    }

    // Extract the wifi configuration. In ArduinoJson v7 a missing key
    // coerces to the literal string "null" when assigned to a String, so
    // read the raw values and reject the config instead of connecting with
    // a bogus SSID/password.
    const char *ssid_str = doc["wifi"]["ssid"];
    const char *password_str = doc["wifi"]["password"];
    if (!ssid_str || ssid_str[0] == '\0' || !password_str)
    {
        Serial.println("Missing WiFi SSID or password in configuration.");
        return false;
    }
    String ssid(ssid_str);
    String password(password_str);

    // Extract the IP address from text to IPAddress
    const char *ip_str = doc["wifi"]["ip"];
    Serial.print("Parsed ssid:");
    Serial.println(ssid);
    // Kept intentionally: the WiFi credential model is deliberate and the
    // serial log is used during bring-up.
    Serial.print("Parsed password:");
    Serial.println(password);
    Serial.print("Parsed ip_str:");
    Serial.println(ip_str ? ip_str : "<missing>");
    IPAddress ip;
    if (!ip_str || sscanf(ip_str, "%hhu.%hhu.%hhu.%hhu", &ip[0], &ip[1], &ip[2], &ip[3]) != 4)
    {
        Serial.println("Failed to parse IP address.");
        return false;
    }

    // Extract the port convert string to int
    const char *port_str = doc["wifi"]["port"];
    Serial.print("Parsed port_str:");
    Serial.println(port_str ? port_str : "<missing>");
    if (!port_str)
    {
        Serial.println("Failed to parse port.");
        return false;
    }
    int port = atoi(port_str);
    if (port < 1 || port > 65535)
    {
        Serial.println("Failed to parse port.");
        return false;
    }
    configWifi(ssid, password, ip, port); // Check order with old project again seems it is stuck here
    Serial.println("Wifi configured.");

    // Create ROS2 entities
    createRos2Entities(this->node_name);
    Serial.println("ROS2 entities created.");

    // Iterate over each component
    const size_t componentCount = doc["components"].size();
    size_t initializedComponents = 0;
    for (size_t i = 0; i < componentCount; i++)
    {
        JsonObject component = doc["components"][i];
        const char *type = component["type"];
        const char *name = component["name"];
        if (!type || !name || name[0] == '\0')
        {
            Serial.printf("Component %d has missing type or name.\n", (int)i);
            continue;
        }
        Serial.printf("Initializing Component %d: %s (%s)\n", (int)i, name, type);

        // Use a factory function to create components
        if (!createComponent(type, name, component))
        {
            Serial.printf("Failed to initialize component: %s (%s)\n", name, type);
        }
        else
        {
            initializedComponents++;
        }
    }

    Serial.printf("Components configured: %d/%d initialized.\n", (int)initializedComponents, (int)componentCount);
    if (componentCount > 0 && initializedComponents == 0)
    {
        Serial.println("No component could be initialized; refusing to report a working robot.");
        return false;
    }
    return true;
}

bool Configuration::createComponent(const char *type, const char *name, JsonObject &component)
{
    if (!type || !name)
    {
        return false;
    }
    if (strcmp(type, "Servo") == 0)
    {
        return createComponentServo(name, component);
    }
    else if (strcmp(type, "HC_SR04") == 0)
    {
        return createComponentHC_SR04(name, component);
    }
    else if (strcmp(type, "N10") == 0)
    {
        return createComponentN10(name, component);
    }
    else if (strcmp(type, "IMU") == 0)
    {
        return createComponentIMU(name, component);
    }
    else
    {
        Serial.printf("Unknown component type: %s\n", type);
        return false;
    }
}

bool Configuration::createComponentServo(const char *name, JsonObject &component)
{
    ServoMotor::ServoMotorFactoryResult servoResult = ServoMotor::createFromJsonServo(name, component, this->publishers, this->subscribers, this->services);
    if (servoResult.servo == nullptr || servoResult.targetTopic == nullptr || servoResult.infoTopic == nullptr)
    {
        Serial.printf("[createComponentServo] Failed to create ServoMotor '%s'.\n", name);
        return false;
    }

    this->addComponent(name, servoResult.servo);
    this->addTopic(servoResult.targetTopic->getName(), servoResult.targetTopic);
    this->addTopic(servoResult.infoTopic->getName(), servoResult.infoTopic);
    return true;
}

bool Configuration::createComponentHC_SR04(const char *name, JsonObject &component)
{
    HC_SR04::HC_SR04FactoryResult result = HC_SR04::createFromJsonHC_SR04(name, component, this->publishers);
    if (result.sensor == nullptr || result.infoTopic == nullptr)
    {
        Serial.printf("[createComponentHC_SR04] Failed to create HC_SR04 '%s'.\n", name);
        return false;
    }

    this->addComponent(name, result.sensor);
    this->addTopic(result.infoTopic->getName(), result.infoTopic);
    return true;
}

bool Configuration::createComponentN10(const char *name, JsonObject &component)
{
    N10Lidar::N10FactoryResult result = N10Lidar::createFromJsonN10(name, component, this->publishers);
    if (result.lidar == nullptr || result.scanTopic == nullptr)
    {
        Serial.printf("[createComponentN10] Failed to create N10 '%s'.\n", name);
        return false;
    }

    this->addComponent(name, result.lidar);
    this->addTopic(result.scanTopic->getName(), result.scanTopic);
    return true;
}

bool Configuration::createComponentIMU(const char *name, JsonObject &component)
{
    MPU9250::MPU9250FactoryResult result = MPU9250::createFromJsonIMU(name, component, this->publishers);
    if (result.imu == nullptr || result.imuTopic == nullptr)
    {
        Serial.printf("[createComponentIMU] Failed to create IMU '%s'.\n", name);
        return false;
    }

    this->addComponent(name, result.imu);
    this->addTopic(result.imuTopic->getName(), result.imuTopic);
    if (result.magTopic != nullptr)
    {
        this->addTopic(result.magTopic->getName(), result.magTopic);
    }
    return true;
}