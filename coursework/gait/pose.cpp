#include "pose.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <poll.h>
#include <spawn.h>
#include <stdexcept>
#include <signal.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace gait
{
namespace
{
void check(int error, const char *action)
{
    if (error)
        throw std::runtime_error(std::string(action) + ": " + std::strerror(error));
}

void transfer(int fd, void *buffer, size_t count, bool writing)
{
    auto *bytes = static_cast<char *>(buffer);
    while (count != 0)
    {
        pollfd request{fd, static_cast<short>(writing ? POLLOUT : POLLIN), 0};
        const int ready = poll(&request, 1, 15000);
        if (ready < 0 && errno == EINTR)
            continue;
        if (ready <= 0)
            throw std::runtime_error("Истекло время ожидания модели позы");
        const auto size = writing ? ::send(fd, bytes, count, 0) : ::read(fd, bytes, count);
        if (size < 0 && errno == EINTR)
            continue;
        if (size <= 0)
            throw std::runtime_error("Модель позы завершилась. Подробности в журнале выполнения.");
        bytes += size;
        count -= size;
    }
}
}

PoseBackend::PoseBackend(const fs::path &python, const fs::path &script, const fs::path &model,
                         const std::string &region, const fs::path &audit)
{
    for (const auto &path : {python, script, model})
        if (!fs::is_regular_file(path))
            throw std::runtime_error("Зависимость MediaPipe не найдена: " + path.string());

    int fds[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0)
        check(errno, "socketpair");
    connection_ = fds[0];
    const int child = fds[1];
    posix_spawn_file_actions_t actions;
    const int init = posix_spawn_file_actions_init(&actions);
    bool child_open = true;
    try
    {
        check(init, "posix_spawn_file_actions_init");
        const int yes = 1;
        if (setsockopt(connection_, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes)) != 0)
            check(errno, "setsockopt");
        check(posix_spawn_file_actions_addclose(&actions, connection_), "close inherited socket");
        check(posix_spawn_file_actions_adddup2(&actions, child, STDIN_FILENO), "redirect stdin");
        check(posix_spawn_file_actions_adddup2(&actions, child, STDOUT_FILENO), "redirect stdout");
        check(posix_spawn_file_actions_addclose(&actions, child), "close child socket");
        std::string executable = python.string(), program = script.string(), weights = model.string();
        std::string mode = region, log = audit.string();
        char *arguments[] = {executable.data(), program.data(), weights.data(),
                             mode.data(), log.empty() ? nullptr : log.data(), nullptr};
        check(posix_spawn(&worker_, executable.c_str(), &actions, nullptr, arguments, environ), "start MediaPipe");
        ::close(child);
        child_open = false;
        char greeting[21];
        receive(greeting, sizeof(greeting));
        if (std::memcmp(greeting, "GAIT1", 5) != 0)
            throw std::runtime_error("Неизвестный протокол MediaPipe");
        version_.assign(greeting+5,16);
        version_.erase(version_.find_last_not_of(' ')+1);
    }
    catch (...)
    {
        if (child_open)
            ::close(child);
        if (!init)
            posix_spawn_file_actions_destroy(&actions);
        close();
        throw;
    }
    posix_spawn_file_actions_destroy(&actions);
}

PoseBackend::~PoseBackend()
{
    close();
}

void PoseBackend::close() noexcept
{
    if (connection_ >= 0)
        ::close(connection_);
    if (worker_ > 0)
    {
        // The socket close ends the input stream. Kill a worker that failed to exit in time.
        for (int attempt = 0; attempt < 50; ++attempt)
        {
            const auto pid = waitpid(worker_, nullptr, WNOHANG);
            if (pid == worker_ || (pid < 0 && errno != EINTR))
                return;
            usleep(10000);
        }
        kill(worker_, SIGKILL);
        while (waitpid(worker_, nullptr, 0) < 0 && errno == EINTR) {}
    }
}

Detection PoseBackend::detect(const rs2::video_frame &rgb, double relative_ms)
{
    struct Header { uint32_t width, height; uint64_t ms; };
    static_assert(sizeof(Header) == 16 && sizeof(Landmark2D) == 16);
    const int64_t time = std::max(previous_ms_ + 1, std::llround(relative_ms));
    previous_ms_ = time;
    const Header header{static_cast<uint32_t>(rgb.get_width()), static_cast<uint32_t>(rgb.get_height()),
                        static_cast<uint64_t>(time)};
    send(&header, sizeof(header));
    const auto *pixels = static_cast<const uint8_t *>(rgb.get_data());
    const size_t row = header.width * 3;
    const size_t stride = rgb.get_stride_in_bytes();
    if (stride == row)
        send(pixels, row * header.height);
    else
        for (size_t y = 0; y < header.height; ++y)
            send(pixels + y * stride, row);
    Detection result;
    receive(&result.people, sizeof(result.people));
    if (result.people > 2)
        throw std::runtime_error("Некорректный ответ MediaPipe");
    if (result.people == 1)
        receive(result.points.data(), result.points.size() * sizeof(Landmark2D));
    return result;
}

void PoseBackend::receive(void *buffer, size_t count)
{
    transfer(connection_, buffer, count, false);
}

void PoseBackend::send(const void *buffer, size_t count)
{
    transfer(connection_, const_cast<void *>(buffer), count, true);
}
}
