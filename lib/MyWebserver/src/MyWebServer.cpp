#include "MyWebServer.h"
#include <ArduinoJson.h>

MyWebServer::MyWebServer()
{
    // Constructor implementation
    this->port = 80;              // Default port
    this->ssid = "MyESP32AP";     // Default SSID
    this->password = ""; // Default password
    this->server = nullptr;
}

MyWebServer::~MyWebServer()
{
    // setup() heap-allocates the server; without this the object (and the
    // WiFiAP it holds) leaks when a component rollback deletes the web
    // server.
    delete this->server;
    this->server = nullptr;
}

void MyWebServer::startWifi()
{
    WiFi.mode(WIFI_AP);
    WiFi.softAP(this->ssid, this->password);
    Serial.println("WiFi started in AP mode");
    Serial.print("IP address: ");
    Serial.println(WiFi.softAPIP());
}

bool MyWebServer::startFS()
{
    if (!SPIFFS.begin())
    {
        Serial.println("Failed to start filesystem.");
        return false;
    }

    Serial.println("Filesystem started.");
    if (!SPIFFS.exists("/index.html"))
    {
        Serial.println("Server not found. Upload the data/ filesystem image with 'pio run -t uploadfs'.");
        return false;
    }

    Serial.println("Server found.");
    return true;
}

void MyWebServer::setup()
{
    startWifi();
    if (!startFS())
    {
        Serial.println("Configuration UI unavailable because the filesystem is not usable.");
        return;
    }

    this->server = new WebServer(this->port);

    // Dynamically create handlers for all files in the /server folder
    createFileHandlers();

    // Add API endpoints for saving and loading configuration
    this->server->on("/api/save-config", HTTP_POST, [this]() {
        handleSaveConfig();
    });

    this->server->on("/api/read-config", HTTP_GET, [this]() {
        handleReadConfig();
    });

    this->server->begin();
    Serial.println("HTTP server started");
}

void MyWebServer::createFileHandlers()
{
    // List all files in the root directory
    File root = SPIFFS.open("/");
    if (!root || !root.isDirectory())
    {
        Serial.println("Failed to open root directory.");
        return;
    }

    // Create handler for root to /index.html
    this->server->on("/", HTTP_GET, [this]()
    {
        handleFileRequest("/index.html");
    });

    File file = root.openNextFile();
    while (file)
    {
        String filePath = "/" + String(file.name());
        // The config files carry the Wi-Fi credentials in plaintext. The AP
        // is open by design, so serving them as static files would expose
        // them to anyone on the air; /api/read-config remains the only path.
        if (filePath == "/config.json" || filePath == "/config.bak" || filePath == "/config.tmp")
        {
            file = root.openNextFile();
            continue;
        }
        Serial.println("Creating handler for: " + filePath);

        // Create a handler for each file
        this->server->on(filePath.c_str(), HTTP_GET, [this, filePath]()
        {
            handleFileRequest(filePath);
        });

        file = root.openNextFile();
    }
}

void MyWebServer::handleFileRequest(const String &filePath)
{
    Serial.println("Serving file: " + filePath);

    String contentType = getContentType(filePath);

    Serial.println("Trying opening file: " + filePath);
    Serial.println("Content type: " + contentType);
    Serial.println("File exists: " + String(SPIFFS.exists(filePath) ? "true" : "false"));

    if (SPIFFS.exists(filePath))
    {
        File file = SPIFFS.open(filePath, "r");
        this->server->streamFile(file, contentType);
        file.close();
    }
    else
    {
        this->server->send(404, "text/plain", "404: Not Found");
    }
}

String MyWebServer::getContentType(const String &uri)
{
    if (uri.endsWith(".html"))
        return "text/html";
    else if (uri.endsWith(".css"))
        return "text/css";
    else if (uri.endsWith(".js"))
        return "text/javascript";
    else if (uri.endsWith(".json"))
        return "application/json";
    else if (uri.endsWith(".png"))
        return "image/png";
    else if (uri.endsWith(".jpg") || uri.endsWith(".jpeg"))
        return "image/jpeg";
    else if (uri.endsWith(".ico"))
        return "image/x-icon";
    else if (uri.endsWith(".svg"))
        return "image/svg+xml";
    return "text/plain";
}

void MyWebServer::handleSaveConfig()
{
    if (this->server->hasArg("plain"))
    {
        String body = this->server->arg("plain");
        if (body.length() > 16384)
        {
            this->server->send(413, "text/plain", "Configuration is too large");
            return;
        }

        JsonDocument document;
        DeserializationError error = deserializeJson(document, body);
        if (error || !document["wifi"].is<JsonObject>() || !document["components"].is<JsonArray>())
        {
            this->server->send(400, "text/plain", "Invalid configuration JSON");
            return;
        }

        File configFile = SPIFFS.open("/config.tmp", "w");
        if (!configFile)
        {
            this->server->send(500, "text/plain", "Failed to open config file for writing");
            return;
        }
        size_t bytesWritten = configFile.print(body);
        configFile.close();
        if (bytesWritten != body.length())
        {
            SPIFFS.remove("/config.tmp");
            this->server->send(500, "text/plain", "Failed to write complete configuration");
            return;
        }
        SPIFFS.remove("/config.bak");
        if (SPIFFS.exists("/config.json") && !SPIFFS.rename("/config.json", "/config.bak"))
        {
            SPIFFS.remove("/config.tmp");
            this->server->send(500, "text/plain", "Failed to preserve current configuration");
            return;
        }
        if (!SPIFFS.rename("/config.tmp", "/config.json"))
        {
            SPIFFS.rename("/config.bak", "/config.json");
            this->server->send(500, "text/plain", "Failed to activate configuration");
            return;
        }
        SPIFFS.remove("/config.bak");
        this->server->send(200, "application/json", "{\"status\":\"success\"}");
        Serial.println("Configuration saved successfully.");
    }
    else
    {
        this->server->send(400, "text/plain", "Bad Request: No configuration data received");
    }
}

void MyWebServer::handleReadConfig()
{
    if (SPIFFS.exists("/config.json"))
    {
        File configFile = SPIFFS.open("/config.json", "r");
        if (!configFile)
        {
            this->server->send(500, "text/plain", "Failed to open config file for reading");
            return;
        }
        String configData = configFile.readString();
        configFile.close();
        this->server->send(200, "application/json", configData);
        Serial.println("Configuration sent successfully.");
    }
    else
    {
        this->server->send(404, "text/plain", "Configuration file not found");
    }
}

void MyWebServer::handle()
{
    if (this->server != nullptr)
    {
        this->server->handleClient();
    }
}