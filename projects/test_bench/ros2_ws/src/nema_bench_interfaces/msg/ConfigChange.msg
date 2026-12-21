# Notification of a change to a config key (category, key and its new JSON value).
# Published on the latched topic /system_config/changes — subscribers receive
# the last consistent value on connect, plus any change.
string category
string key
string value_json
