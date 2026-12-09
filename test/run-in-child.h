/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * \file
 * Run a part of a test in a child process, for the cases that end with an abort.
 */

#ifndef P4SIM_TEST_RUN_IN_CHILD_H
#define P4SIM_TEST_RUN_IN_CHILD_H

#include <array>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <functional>
#include <iostream>
#include <string>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

namespace p4sim_test
{

/// How a child process of RunInChild() ended
struct ChildResult
{
    bool aborted;       ///< whether with SIGABRT, as NS_ABORT_MSG ends a process
    std::string output; ///< what it wrote to its standard output and error
};

/**
 * Run \p f in a child process. An abort (NS_ABORT_MSG) ends the process, so a
 * test sees one only in a child. The child writes no core file, and it ends
 * with _exit(0) when \p f returns.
 * \param f what the child runs
 * \return how the child ended, and what it wrote
 */
inline ChildResult
RunInChild(const std::function<void()>& f)
{
    // The child must not write what this process has buffered
    std::cout.flush();
    std::cerr.flush();
    std::fflush(nullptr);
    int out[2];
    if (pipe(out) != 0)
    {
        return {false, "cannot create a pipe"};
    }
    const pid_t pid = fork();
    if (pid < 0)
    {
        close(out[0]);
        close(out[1]);
        return {false, "cannot fork"};
    }
    if (pid == 0)
    {
        const rlimit noCore{0, 0};
        setrlimit(RLIMIT_CORE, &noCore);
        dup2(out[1], STDOUT_FILENO);
        dup2(out[1], STDERR_FILENO);
        close(out[0]);
        close(out[1]);
        f();
        std::cout.flush();
        std::fflush(nullptr);
        _exit(0);
    }
    close(out[1]);
    std::string output;
    std::array<char, 4096> buffer;
    for (ssize_t n; (n = read(out[0], buffer.data(), buffer.size())) != 0;)
    {
        if (n > 0)
        {
            output.append(buffer.data(), n);
        }
        else if (errno != EINTR)
        {
            break;
        }
    }
    close(out[0]);
    int status = 0;
    while (waitpid(pid, &status, 0) < 0 && errno == EINTR)
    {
    }
    return {WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT, output};
}

} // namespace p4sim_test

#endif /* P4SIM_TEST_RUN_IN_CHILD_H */
