#include "common.hpp"

int main(int argc, char** argv) try {
    if (argc != 4) throw std::invalid_argument("observer PORT ARM SECONDS");
    std::vector<std::unique_ptr<Reader>> readers;
    for (auto& arm : arms(argv[2])) readers.emplace_back(new Reader(std::stoi(argv[1]), arm, "observer"));
    std::cout << "subscribed" << std::endl;
    auto until = Now() + int64_t(std::stod(argv[3]) * 1e9);
    while (Now() < until && !std::ifstream("observer.stop")) std::this_thread::sleep_for(20ms);
    for (auto& r : readers) std::cout << r->observer.status() << '\n';
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
