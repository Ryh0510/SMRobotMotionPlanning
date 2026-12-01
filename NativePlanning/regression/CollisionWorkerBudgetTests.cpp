#include "CollisionWorkerBudget.h"
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace rws_native_planning::detail;
static void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
int main() {
    try {
        for (const auto& pair : std::vector<std::pair<unsigned,int>>{{0,1},{1,1},{2,1},{4,3},{8,6},{16,12},{32,25},{64,51},{128,102}}) {
            require(collisionWorkerBudget(pair.first) == pair.second, "80 percent is rounded down with a minimum of one");
        }
        require(collisionWorkerBudget(32, 1) == 1, "Ordered serial callers remain serial");
        require(collisionWorkerBudget(32, 8) == 8, "Explicit smaller worker requests are preserved");
        require(collisionWorkerBudget(32, 100) == 25, "Explicit requests cannot exceed the budget");
#ifdef _WIN32
        DWORD_PTR original = 0, system = 0;
        if (GetProcessAffinityMask(GetCurrentProcess(), &original, &system) && original) {
            struct Restore { DWORD_PTR mask; ~Restore() { SetProcessAffinityMask(GetCurrentProcess(), mask); } } restore{original};
            DWORD_PTR subset = 0;
            unsigned count = 0;
            for (DWORD_PTR bit = 1; bit && count < 4; bit <<= 1) if (original & bit) { subset |= bit; ++count; }
            require(SetProcessAffinityMask(GetCurrentProcess(), subset) != 0, "Test process affinity can be restricted");
            require(availableCollisionProcessors() <= count && collisionWorkerCount() <= collisionWorkerBudget(count),
                "Worker allocation respects the process affinity restriction");
        }
#endif
        const auto available = availableCollisionProcessors();
        const auto workers = collisionWorkerCount();
        std::vector<int> result(1000, 0);
        int actual = 0;
        omp_set_dynamic(0);
        #pragma omp parallel num_threads(workers)
        {
            #pragma omp single
            actual = omp_get_num_threads();
            #pragma omp for
            for (int i = 0; i < 1000; ++i) result[i] = i*i;
        }
        require(actual >= 1 && actual <= workers, "OpenMP team obeys the budget");
        for (int i = 0; i < 1000; ++i) require(result[i] == i*i, "Every work item completes exactly");
        std::cout << "Available logical threads=" << available << "; 80% budget=" << workers
                  << "; actual OpenMP workers=" << actual << "; policy and affinity checks passed.\n";
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
