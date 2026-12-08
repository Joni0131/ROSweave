// Host-side mock of the ArduinoJson v7 API surface used by
// ServoMotor::createFromJsonServo (lib/Motor/src/ServoMotor.cpp).
//
// The factory only reads a flat component object: config scalars via
// `variant | default`, the motor type via implicit const char* conversion,
// and the pins array via size()/operator[]. JsonVariant implements exactly
// that surface with real value semantics (deep copies); JsonObject and
// JsonArray are aliases, mirroring how the factory uses them. The tests
// build config trees directly with the assignment operators instead of
// parsing JSON text. This header must never be added to the ESP32
// firmware include path; it exists solely for `pio test -e native`.
#ifndef MOCK_ARDUINOJSON_H
#define MOCK_ARDUINOJSON_H

#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

class JsonVariant
{
public:
    enum class Kind
    {
        Null,
        Int,
        Double,
        Bool,
        String,
        Object,
        Array
    };

    JsonVariant() = default;

    // Deep copy: children are recursively duplicated so the firmware can
    // hold its own copy of a config subtree.
    JsonVariant(const JsonVariant &other)
    {
        copyFrom(other);
    }

    JsonVariant &operator=(const JsonVariant &other)
    {
        if (this != &other)
        {
            clear();
            copyFrom(other);
        }
        return *this;
    }

    Kind kind() const
    {
        return kind_;
    }

    // --- test-side builders -------------------------------------------------

    // Force the variant to be an object/array (clearing other contents) and
    // return itself so calls can be chained: v["pins"].asArray().pushBack(...).
    JsonVariant &asObject()
    {
        if (kind_ != Kind::Object)
        {
            clear();
            kind_ = Kind::Object;
        }
        return *this;
    }

    JsonVariant &asArray()
    {
        if (kind_ != Kind::Array)
        {
            clear();
            kind_ = Kind::Array;
        }
        return *this;
    }

    void pushBack(const JsonVariant &value)
    {
        asArray();
        arr_.push_back(std::make_unique<JsonVariant>(value));
    }

    // --- subscripting -------------------------------------------------------

    // Object member access; a missing key is inserted as Null (same
    // observable behaviour as the real ArduinoJson non-const operator[]
    // for the read paths the firmware uses).
    JsonVariant &operator[](const char *key)
    {
        if (kind_ == Kind::Null)
        {
            kind_ = Kind::Object;
        }
        if (kind_ != Kind::Object)
        {
            return nullMember();
        }
        auto it = obj_.find(key);
        if (it == obj_.end())
        {
            it = obj_.emplace(key, std::make_unique<JsonVariant>()).first;
        }
        return *it->second;
    }

    // Array element access; grows the array with Null entries as needed.
    JsonVariant &operator[](int index)
    {
        if (index < 0)
        {
            return nullMember();
        }
        if (kind_ == Kind::Null)
        {
            kind_ = Kind::Array;
        }
        if (kind_ != Kind::Array)
        {
            return nullMember();
        }
        if ((size_t)index >= arr_.size())
        {
            arr_.resize((size_t)index + 1);
        }
        return *arr_[(size_t)index];
    }

    size_t size() const
    {
        switch (kind_)
        {
        case Kind::Object:
            return obj_.size();
        case Kind::Array:
            return arr_.size();
        default:
            return 0;
        }
    }

    // --- value assignment ---------------------------------------------------

    JsonVariant &operator=(int value)
    {
        clear();
        kind_ = Kind::Int;
        int_ = value;
        return *this;
    }

    JsonVariant &operator=(double value)
    {
        clear();
        kind_ = Kind::Double;
        double_ = value;
        return *this;
    }

    JsonVariant &operator=(bool value)
    {
        clear();
        kind_ = Kind::Bool;
        bool_ = value;
        return *this;
    }

    JsonVariant &operator=(const char *value)
    {
        clear();
        if (value != nullptr)
        {
            kind_ = Kind::String;
            str_ = value;
        }
        return *this;
    }

    // --- reading values -----------------------------------------------------

    // `variant | defaultValue`: the firmware's only read pattern. Returns
    // the stored value converted to T, or the default when the variant is
    // null or not convertible. The parameter is taken by value so string
    // literals (`| "base_link"`) deduce T as const char* instead of an
    // array type.
    template <typename T>
    T operator|(T defaultValue) const
    {
        if constexpr (std::is_same<T, const char *>::value)
        {
            return (kind_ == Kind::String) ? str_.c_str() : defaultValue;
        }
        else if constexpr (std::is_arithmetic_v<T>)
        {
            switch (kind_)
            {
            case Kind::Int:
                return static_cast<T>(int_);
            case Kind::Double:
                return static_cast<T>(double_);
            case Kind::Bool:
                return static_cast<T>(bool_);
            default:
                return defaultValue;
            }
        }
        else
        {
            return defaultValue;
        }
    }

    // Implicit conversion used for `const char *motorTypeStr =
    // component["config"]["type"]`: the stored string or nullptr.
    operator const char *() const
    {
        return (kind_ == Kind::String) ? str_.c_str() : nullptr;
    }

private:
    void clear()
    {
        kind_ = Kind::Null;
        int_ = 0;
        double_ = 0.0;
        bool_ = false;
        str_.clear();
        obj_.clear();
        arr_.clear();
    }

    void copyFrom(const JsonVariant &other)
    {
        kind_ = other.kind_;
        int_ = other.int_;
        double_ = other.double_;
        bool_ = other.bool_;
        str_ = other.str_;
        for (const auto &entry : other.obj_)
        {
            obj_.emplace(entry.first, std::make_unique<JsonVariant>(*entry.second));
        }
        for (const auto &element : other.arr_)
        {
            arr_.push_back(std::make_unique<JsonVariant>(*element));
        }
    }

    // Stable placeholder for subscripting a variant that is not the right
    // container kind; reads yield null/default.
    static JsonVariant &nullMember()
    {
        static JsonVariant null;
        return null;
    }

    Kind kind_ = Kind::Null;
    int int_ = 0;
    double double_ = 0.0;
    bool bool_ = false;
    std::string str_;
    std::map<std::string, std::unique_ptr<JsonVariant>> obj_;
    std::vector<std::unique_ptr<JsonVariant>> arr_;
};

using JsonObject = JsonVariant;
using JsonArray = JsonVariant;

#endif // MOCK_ARDUINOJSON_H