#include <array>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sched.h>
#include <signal.h>

static constexpr unsigned GPIO = 17;
static constexpr unsigned FSEL_REG = GPIO / 10;
static constexpr unsigned FSEL_SHIFT = (GPIO % 10) * 3;
static constexpr unsigned PULL_REG = (0xE4 / 4) + (GPIO / 16);
static constexpr unsigned PULL_SHIFT = (GPIO % 16) * 2;
static constexpr uint64_t BIT_NS = 104167;
static volatile sig_atomic_t interrupted = 0;

static void on_signal(int) { interrupted = 1; }

static uint64_t now_ns()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
}

static void wait_until(uint64_t t)
{
    while (!interrupted && now_ns() < t) {}
}


class RealtimeGuard {
public:
    bool enter()
    {
        old_policy = sched_getscheduler(0);
        if (old_policy < 0) return false;
        if (sched_getparam(0, &old_param) < 0) return false;

        sched_param rt{};
        rt.sched_priority = 10;
        if (sched_setscheduler(0, SCHED_FIFO, &rt) < 0) {
            perror("sched_setscheduler");
            return false;
        }
        active = true;
        return true;
    }

    ~RealtimeGuard()
    {
        if (active && sched_setscheduler(0, old_policy, &old_param) < 0)
            perror("restore scheduler");
    }

private:
    int old_policy = -1;
    sched_param old_param{};
    bool active = false;
};

class GPIO17 {
public:
    bool open_device()
    {
        fd = open("/dev/gpiomem", O_RDWR | O_SYNC);
        if (fd < 0) {
            perror("open /dev/gpiomem");
            return false;
        }

        void* p = mmap(nullptr, 4096, PROT_READ | PROT_WRITE,
                       MAP_SHARED, fd, 0);
        if (p == MAP_FAILED) {
            perror("mmap");
            close(fd);
            fd = -1;
            return false;
        }

        r = static_cast<volatile uint32_t*>(p);

        saved_fsel = r[FSEL_REG];
        saved_func = (saved_fsel >> FSEL_SHIFT) & 7;
        saved_pull = (r[PULL_REG] >> PULL_SHIFT) & 3;

        if (saved_func != 0) {
            fprintf(stderr, "GPIO17 is not input; refusing\\n");
            return false;
        }

        valid = true;
        valid = true;
        set_pullup();

        if (!level()) {
            fprintf(stderr, "GPIO17 is LOW; refusing TX\\n");
            return false;
        }

        return true;
    }

    ~GPIO17()
    {
        if (r) {
            if (valid) {
                set_input();
                uint32_t current = r[FSEL_REG];
                current = (current & ~(7u << FSEL_SHIFT)) |
                          (saved_func << FSEL_SHIFT);
                r[FSEL_REG] = current;

                uint32_t pull = r[PULL_REG];
                pull = (pull & ~(3u << PULL_SHIFT)) |
                       (saved_pull << PULL_SHIFT);
                r[PULL_REG] = pull;
                __sync_synchronize();
            }
            munmap((void*)r, 4096);
        }
        if (fd >= 0) close(fd);
    }

    bool level() const
    {
        return (r[0x34 / 4] & (1u << GPIO)) != 0;
    }

    void set_pullup()
    {
        uint32_t v = r[PULL_REG];
        v = (v & ~(3u << PULL_SHIFT)) | (1u << PULL_SHIFT);
        r[PULL_REG] = v;
        __sync_synchronize();
    }

    void set_input()
    {
        uint32_t v = r[FSEL_REG];
        v &= ~(7u << FSEL_SHIFT);
        r[FSEL_REG] = v;
        __sync_synchronize();
    }

    void set_low()
    {
        // Set output latch LOW before enabling output.
        r[0x28 / 4] = 1u << GPIO;
        __sync_synchronize();

        uint32_t v = r[FSEL_REG];
        v = (v & ~(7u << FSEL_SHIFT)) | (1u << FSEL_SHIFT);
        r[FSEL_REG] = v;
        __sync_synchronize();
    }

private:
    int fd = -1;
    volatile uint32_t* r = nullptr;
    uint32_t saved_fsel = 0;
    uint32_t saved_func = 0;
    uint32_t saved_pull = 0;
    bool valid = false;
};

static std::array<uint8_t, 16> make_request(char command, uint16_t value = 0)
{
    std::array<uint8_t, 16> p{};
    p[0] = 0x0F;
    p[1] = static_cast<uint8_t>(command);
    p[2] = value & 0xFF;
    p[3] = (value >> 8) & 0xFF;

    unsigned sum = 0;
    for (int i = 1; i < 14; ++i) sum += p[i];
    p[14] = sum & 0xFF;
    return p;
}

static bool transmit(GPIO17& gpio,
                     const std::array<uint8_t, 16>& packet,
                     uint64_t& max_late)
{
    uint64_t start = now_ns() + 5000000ULL;
    unsigned index = 0;

    for (uint8_t byte : packet) {
        for (int bit = -1; bit <= 8; ++bit) {
            bool high = bit == 8 ||
                        (bit >= 0 && ((byte >> bit) & 1));

            uint64_t target = start + uint64_t(index) * BIT_NS;
            wait_until(target);
            if (interrupted) return false;

            uint64_t late = now_ns() - target;
            max_late = std::max(max_late, late);

            if (high)
                gpio.set_input();
            else
                gpio.set_low();

            ++index;
        }
    }

    // Final stop bit has already released the line.
    wait_until(start + uint64_t(index) * BIT_NS);
    gpio.set_input();
    return !interrupted;
}

static std::vector<uint8_t> receive(GPIO17& gpio, unsigned& falling_edges, bool& initial_level)
{
    std::vector<uint8_t> bytes;
    uint64_t deadline = now_ns() + 700000000ULL;
    initial_level = gpio.level();
    bool previous = initial_level;

    while (!interrupted && now_ns() < deadline &&
           bytes.size() < 64) {
        bool current = gpio.level();

        if (previous && !current) {
            ++falling_edges;
            uint64_t start = now_ns();

            // Validate start bit.
            wait_until(start + BIT_NS / 2);
            if (gpio.level()) {
                previous = gpio.level();
                continue;
            }

            uint8_t value = 0;
            for (int bit = 0; bit < 8; ++bit) {
                wait_until(start + BIT_NS * (3 + 2 * bit) / 2);
                if (gpio.level())
                    value |= uint8_t(1u << bit);
            }

            wait_until(start + BIT_NS * 19 / 2);
            if (gpio.level())
                bytes.push_back(value);

            wait_until(start + BIT_NS * 10);
            previous = true;
        } else {
            previous = current;
        }
    }

    return bytes;
}

static bool validate(const std::vector<uint8_t>& b, uint16_t expected)
{
    for (size_t i = 0; i + 16 <= b.size(); ++i) {
        if (b[i] != 0x0F || b[i + 1] != 'v' || b[i + 15] != 0)
            continue;

        unsigned sum = 0;
        for (int j = 1; j < 14; ++j) sum += b[i + j];
        if ((sum & 0xFF) != b[i + 14]) continue;

        uint16_t actual = uint16_t(b[i + 2]) |
                          (uint16_t(b[i + 3]) << 8);

        printf("VALID TRAMP v RESPONSE\n");
        printf("Actual frequency: %u MHz\n", actual);
        printf("Expected frequency: %u MHz\n", expected);

        if (actual != expected) {
            fprintf(stderr, "VERIFY FAILED\n");
            return false;
        }

        printf("CONFIRMED frequency: %u MHz\n", actual);
        return true;
    }

    fprintf(stderr, "No valid Tramp v response\n");
    return false;
}

int main(int argc, char** argv)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (argc != 3 || std::strcmp(argv[1], "--freq") != 0) {
        fprintf(stderr, "Usage: %s --freq MHz\n", argv[0]);
        return 2;
    }

    char* endptr = nullptr;
    long parsed = std::strtol(argv[2], &endptr, 10);
    if (!endptr || *endptr != '\0' || parsed < 3000 || parsed > 4000) {
        fprintf(stderr, "Invalid frequency\n");
        return 2;
    }

    static constexpr std::array<uint16_t, 20> allowed = {
        3083, 3114, 3145, 3207, 3238, 3269,
        3255, 3275, 3295, 3315, 3335, 3170,
        3345, 3420, 3495, 3380, 3405, 3455,
        3480, 3350
    };

    uint16_t target = static_cast<uint16_t>(parsed);
    if (std::find(allowed.begin(), allowed.end(), target) == allowed.end()) {
        fprintf(stderr, "Frequency is not in RC10 whitelist: %u\n", target);
        return 2;
    }

    GPIO17 gpio;
    if (!gpio.open_device()) return 1;

    printf("GPIO17 ready, idle HIGH\n");
    printf("Requesting frequency: %u MHz\n", target);

    uint64_t max_late = 0;
    unsigned falling_edges = 0;
    bool initial_level = false;
    std::vector<uint8_t> bytes;
    bool tx_ok = false;

    {
        RealtimeGuard realtime;
        if (!realtime.enter()) return 1;

        auto set_packet = make_request('F', target);
        printf("TX: Tramp F frequency command\n");

        tx_ok = transmit(gpio, set_packet, max_late);

        if (tx_ok) {
            wait_until(now_ns() + 150000000ULL);

            auto verify_packet = make_request('v');
            printf("TX: Tramp v verification request\n");

            tx_ok = transmit(gpio, verify_packet, max_late);
        }

        if (tx_ok)
            bytes = receive(gpio, falling_edges, initial_level);
    }

    if (!tx_ok) {
        fprintf(stderr, "TX interrupted\n");
        return 1;
    }

    printf("Maximum TX scheduling lateness: %llu ns\n",
           (unsigned long long)max_late);
    printf("RX: received bytes: %zu\n", bytes.size());
    printf("RX falling edges: %u\n", falling_edges);
    printf("RX initial GPIO17: %s\n", initial_level ? "HIGH" : "LOW");

    for (auto b : bytes) printf("%02X ", b);
    puts("");

    return validate(bytes, target) ? 0 : 3;
}
