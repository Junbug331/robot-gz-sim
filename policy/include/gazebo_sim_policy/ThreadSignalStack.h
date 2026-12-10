#pragma once

#include <cerrno>
#include <csignal>
#include <cstddef>
#include <cstring>
#include <string>

#include <sys/mman.h>
#include <unistd.h>

namespace gazebo_sim
{

constexpr std::size_t kSignalStackBytes = 64 * 1024;

// Installs a per-thread alternate signal stack under a guard page so a stack overflow
// on this thread can still enter an SA_ONSTACK fatal signal handler.
class ThreadSignalStack
{
public:
    ThreadSignalStack()
    {
        const long        page         = ::sysconf(_SC_PAGESIZE);
        const std::size_t guard        = page > 0 ? static_cast<std::size_t>(page) : 4096u;
        const std::size_t mapped_bytes = guard + kSignalStackBytes;
        void *const       mapped       = ::mmap(nullptr, mapped_bytes, PROT_READ | PROT_WRITE,
                                                MAP_PRIVATE | MAP_ANONYMOUS | MAP_STACK, -1, 0);
        if (mapped == MAP_FAILED)
        {
            error_ = std::string("mmap(") + std::to_string(mapped_bytes) + " bytes) failed: " + std::strerror(errno);
            return;
        }
        ::mprotect(mapped, guard, PROT_NONE);
        stack_t stack{};
        stack.ss_sp   = static_cast<char *>(mapped) + guard;
        stack.ss_size = kSignalStackBytes;
        if (::sigaltstack(&stack, nullptr) != 0)
        {
            error_ = std::string("sigaltstack failed: ") + std::strerror(errno);
            ::munmap(mapped, mapped_bytes);
            return;
        }
        guard_bytes_ = guard;
        memory_      = mapped;
    }

    ~ThreadSignalStack()
    {
        if (memory_ == nullptr) return;
        stack_t disabled{};
        disabled.ss_flags = SS_DISABLE;
        ::sigaltstack(&disabled, nullptr);
        ::munmap(memory_, guard_bytes_ + kSignalStackBytes);
    }

    ThreadSignalStack(const ThreadSignalStack &)            = delete;
    ThreadSignalStack &operator=(const ThreadSignalStack &) = delete;

    bool               installed() const { return memory_ != nullptr; }
    const std::string &error() const { return error_; }

private:
    void       *memory_      = nullptr;
    std::size_t guard_bytes_ = 0;
    std::string error_;
};

}  // namespace gazebo_sim
