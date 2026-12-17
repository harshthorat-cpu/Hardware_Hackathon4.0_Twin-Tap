// Commands pass through a queue between two tasks, so a stop is seen even during a move:
//   reader task:  commands_receive()   handles a stop at once, then queues the line
//   machine task: commands_run_next()  runs queued lines in order and prints every reply
#pragma once

void commands_init(void);
void commands_receive(const char *line);  // NULL means the line was too long
void commands_run_next(void);             // waits for a line, then runs it
