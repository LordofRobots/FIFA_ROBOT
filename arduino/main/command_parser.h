// ============================================================================
//  command_parser.h - Line-based serial console
//
//  Commands are "<name> <arg> <arg> ...\n". Four are registered in
//  setup_command_parser():
//
//    log <name> <0/1> [0/1]   enable/disable a telemetry stream
//    set <setting> <value>    write a tunable ("set pid P 6")
//    get <setting>            read a tunable  ("get pid P")
//    call <handler> [args]    invoke a named callback
//
//  Input is collected a character at a time so the parser never blocks waiting
//  for a full line.
// ============================================================================

#ifndef COMMAND_PARSER_H
#define COMMAND_PARSER_H

#define MAX_COMMAND_LENGTH 128
#define MAX_ARGS 12
#define MAX_COMMANDS 16
#define COMMAND_TERMINATOR '\n'
#define ARG_DELIMITER ' '

struct Command
{
    const char *name;
    void (*handler)(char *args[], int argCount);
};

class SerialCommandParser
{
public:
    SerialCommandParser();

    // Registers a handler. Silently ignored past MAX_COMMANDS.
    void addCommand(const char *name, void (*handler)(char *args[], int argCount));

    void update(); // Call in loop()

    // Echo received characters back, for use from a terminal.
    void setEcho(bool echo);

    // Tokenises one complete line in place and dispatches it.
    void processCommand(char *raw);

private:
    char _buffer[MAX_COMMAND_LENGTH];
    int _bufferPos;
    bool _echo;
    Command _commands[MAX_COMMANDS];
    int _commandCount;

    void dispatch(const char *name, char *args[], int argCount);
};

extern SerialCommandParser parser;

// --- Command handlers ---
void cmd_call(char *args[], int n);
void cmd_get(char *args[], int n);
void cmd_set(char *args[], int n);
void cmd_log(char *args[], int n);

void setup_command_parser();

// Console task; defined in tasks.cpp.
void command_parser_task(void *param);

#endif
