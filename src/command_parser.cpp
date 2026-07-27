// ============================================================================
//  command_parser.cpp - Console tokenising, dispatch and command handlers
// ============================================================================

#include "command_parser.h"
#include "Arduino.h"
#include "motors.h"
#include "logging.h"
#include "settings.h"
#include "command_call.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

SerialCommandParser parser;

// Command replies bypass the telemetry queue, so the sender task is paused for
// the duration to stop log lines interleaving with the reply.
static void emit_response(const char *msg)
{
    if (msg == NULL)
    {
        return;
    }

    logging_pause_task();
    Serial.printf("%s", msg);
    logging_resume_task();
}

void setup_command_parser()
{
    parser.addCommand("log", cmd_log);
    parser.addCommand("set", cmd_set);
    parser.addCommand("get", cmd_get);
    parser.addCommand("call", cmd_call);
    parser.setEcho(true);
}

// ---------------------------------------------------------------------------
//  Handlers
// ---------------------------------------------------------------------------

// "call <handler> [args]" - invokes a callback from command_call.cpp.
void cmd_call(char *args[], int n)
{
    char log_buf[64];

    if (n < 1)
    {
        snprintf(log_buf, sizeof(log_buf), "Usage: call <handler_name>\n");
        emit_response(log_buf);

        return;
    }

    // Handled here rather than through the callback table because it is the
    // only callback that takes arguments.
    if (strcmp(args[0], "set_firing_color") == 0)
    {
        if (n < 4)
        {
            snprintf(log_buf, sizeof(log_buf), "Usage: call set_firing_color <r> <g> <b>\n");
            emit_response(log_buf);
            return;
        }

        float r = atof(args[1]);
        float g = atof(args[2]);
        float b = atof(args[3]);
        set_firing_color(r, g, b);

        snprintf(log_buf, sizeof(log_buf), "Called %s (%0.1f, %0.1f, %0.1f)\n", args[0], r, g, b);
        emit_response(log_buf);
        return;
    }

    int callback_indx = callback_index_from_string(args[0]);

    if (callback_indx == -1)
    {
        snprintf(log_buf, sizeof(log_buf), "Uknown callback: %s\n", args[0]);
        emit_response(log_buf);
        return;
    }

    call_command(callback_indx);

    snprintf(log_buf, sizeof(log_buf), "Called %s\n", args[0]);
    emit_response(log_buf);
}

// "get <setting>" - reads a tunable. PID gains take an extra P/I/D argument.
void cmd_get(char *args[], int n)
{
    char log_buf[64];

    if (n < 1)
    {
        snprintf(log_buf, sizeof(log_buf), "Usage: get <setting>\n");
        emit_response(log_buf);

        return;
    }

    int setting_indx = setting_index_from_string(args[0]);

    if (setting_indx == -1)
    {
        snprintf(log_buf, sizeof(log_buf), "Uknown setting: %s\n", args[0]);
        emit_response(log_buf);

        return;
    }

    if (setting_indx == PID_SETTING_INDX)
    {
        if (n < 2)
        {
            snprintf(log_buf, sizeof(log_buf), "Too few arguments\n");
            emit_response(log_buf);

            return;
        }
        get_setting_pid(args[1]);
        return;
    }

    // A known name can still be unbound if setup_settings() never pointed it
    // at a variable.
    if (settings_array[setting_indx] == NULL)
    {
        snprintf(log_buf, sizeof(log_buf), "Setting not initialized: %s\n", args[0]);
        emit_response(log_buf);
        return;
    }

    float setting = *settings_array[setting_indx];

    snprintf(log_buf, sizeof(log_buf), "%s is set to: %f\n", args[0], setting);
    emit_response(log_buf);
}

// "set <setting> <value>" - writes a tunable through settings_array.
void cmd_set(char *args[], int n)
{
    char log_buf[64];

    if (n < 2)
    {
        snprintf(log_buf, sizeof(log_buf), "Usage: set <setting> <float>\n");
        emit_response(log_buf);

        return;
    }

    int setting_indx = setting_index_from_string(args[0]);

    if (setting_indx == -1)
    {
        snprintf(log_buf, sizeof(log_buf), "Uknown setting: %s\n", args[0]);
        emit_response(log_buf);

        return;
    }

    if (setting_indx == PID_SETTING_INDX)
    {
        if (n < 3)
        {
            snprintf(log_buf, sizeof(log_buf), "Too few arguments\n");
            emit_response(log_buf);

            return;
        }

        set_setting_pid(args[1], args[2]);
        return;
    }

    float setting = atof(args[1]);

    if (settings_array[setting_indx] == NULL)
    {
        snprintf(log_buf, sizeof(log_buf), "Setting not initialized: %s\n", args[0]);
        emit_response(log_buf);
        return;
    }

    *settings_array[setting_indx] = setting;

    snprintf(log_buf, sizeof(log_buf), "setting: %s to %f\n", args[0], setting);
    emit_response(log_buf);
}

// "log <name> <0/1> [0/1]" - the third argument is a legacy web-logging flag:
// it is validated and echoed, but only the serial flag is applied.
void cmd_log(char *args[], int n)
{
    char log_buf[64];

    if (n < 2)
    {
        snprintf(log_buf, sizeof(log_buf), "Usage: log <option> <0/1> <0/1>\n");
        emit_response(log_buf);

        return;
    }

    int log_indx = log_index_from_string(args[0]);
    int serial_log = atoi(args[1]);
    int web_log;

    if (n < 3)
        web_log = 0;
    else
    {
        web_log = atoi(args[2]);
    }

    if (log_indx == -1)
    {
        snprintf(log_buf, sizeof(log_buf), "Uknown log: %s\n", args[0]);
        emit_response(log_buf);
        return;
    }

    if (!(serial_log == 1 || serial_log == 0) || !(web_log == 1 || web_log == 0))
    {
        snprintf(log_buf, sizeof(log_buf), "Unknown setting\n");
        emit_response(log_buf);

        return;
    }

    set_log_state(log_indx, serial_log);

    snprintf(log_buf, sizeof(log_buf), "%s logging: %d %d\n", args[0], serial_log, web_log);
    emit_response(log_buf);
}

// ---------------------------------------------------------------------------
//  SerialCommandParser
// ---------------------------------------------------------------------------

SerialCommandParser::SerialCommandParser()
    : _bufferPos(0), _echo(false), _commandCount(0) {}

void SerialCommandParser::setEcho(bool echo) { _echo = echo; }

void SerialCommandParser::addCommand(const char *name, void (*handler)(char *args[], int argCount))
{
    if (_commandCount >= MAX_COMMANDS)
        return;
    _commands[_commandCount++] = {name, handler};
}

// Drains whatever is in the RX buffer, handling one line at a time. Also
// supports backspace so commands can be typed by hand in a terminal.
void SerialCommandParser::update()
{
    while (Serial.available())
    {
        char c = Serial.read();
        if (_echo)
            Serial.print(c);

        if (c == '\r')
            continue; // strip CR

        if (c == '\b' || c == 0x7F)
        { // backspace or DEL
            if (_bufferPos > 0)
            {
                _bufferPos--;
                if (_echo)
                    Serial.print(F("\b \b")); // erase char on terminal
            }
            continue;
        }

        if (c == COMMAND_TERMINATOR)
        {
            _buffer[_bufferPos] = '\0';
            if (_bufferPos > 0)
                processCommand(_buffer);
            _bufferPos = 0;
        }
        else if (_bufferPos < MAX_COMMAND_LENGTH - 1)
        {
            _buffer[_bufferPos++] = c;
        }
        // else: silently drop overflow characters
    }
}

// Splits the line on spaces. strtok writes into `raw`, so the arg pointers
// point into the caller's buffer and are only valid until the next line.
void SerialCommandParser::processCommand(char *raw)
{
    char *args[MAX_ARGS];
    int argCount = 0;

    // First token = command name
    char *token = strtok(raw, " ");
    if (!token)
        return;
    const char *cmdName = token;

    // Remaining tokens = arguments
    while (argCount < MAX_ARGS)
    {
        token = strtok(nullptr, " ");
        if (!token)
            break;
        args[argCount++] = token;
    }

    dispatch(cmdName, args, argCount);
}

void SerialCommandParser::dispatch(const char *name, char *args[], int argCount)
{
    char log_buf[32];

    // Case-insensitive, so "SET" and "set" both work.
    for (int i = 0; i < _commandCount; i++)
    {
        if (strcasecmp(_commands[i].name, name) == 0)
        {
            _commands[i].handler(args, argCount);
            return;
        }
    }

    snprintf(log_buf, sizeof(log_buf), "Unknown command: %s\n", name);
    emit_response(log_buf);
}
