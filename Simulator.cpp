#include <iostream>
#include <vector>
#include <array>
#include <cstdint>
#include <stdexcept>
using namespace std;

constexpr int REG_COUNT = 8;
constexpr int MEM_WORDS = 1 << 16;
constexpr int ROB_SIZE  = 8;

enum class Op {LOAD, STORE, BEQ, CALL, RET, ADD, SUB, NOR, MUL};
enum class FU {LOAD, STORE, BEQ, CALL_RET, ADD_SUB, NOR, MUL};

struct FUConfig {
    int numRS;
    int execCycles;   // for LOAD/STORE: address calc only
    int memCycles;    // LOAD: read at execute; STORE: write at commit
};

// order matches enum FU
const array<FUConfig, 7> CONFIG = {{
    {2, 2, 2},  // LOAD
    {1, 2, 2},  // STORE
    {2, 1, 0},  // BEQ
    {1, 1, 0},  // CALL/RET
    {2, 2, 0},  // ADD/SUB
    {1, 1, 0},  // NOR
    {1, 12, 0}  // MUL
}};


struct Memory{
    vector<int16_t> Mem;

    void populate_mem();
    void load_data_into_mem(int16_t address, int16_t data);
};

struct RegFile{
    vector<int16_t> reg;
};

struct ROBEntry{
    bool taken = false;
    uint16_t target = 0;
};

struct ReservationStation {
    int Qj = -1;
    int Qk = -1;
    uint16_t Vj = 0;
    uint16_t Vk = 0;
    bool busy = false;
    int dest = -1;
    int16_t imm = 0;
    uint16_t pc = 0;
};

class Simulator {


    public:
    // ================= SETUP, I/O, REPORTING =================
    // TODO [Member 1]
    Simulator(const array<FUConfig, 7>& config = CONFIG);
    // TODO [Member 1]
    void setStartAddress(uint16_t addr);
    // TODO [Member 1]: validates ranges (5-bit load/store offset, 7-bit call label)
    bool parseInstruction(const string& line, Instruction& out);
    // TODO [Member 1]
    void addInstruction(const Instruction& inst);
    // TODO [Member 1]
    void loadData(uint16_t addr, uint16_t value);
    // TODO [Member 1]: loops step() until the program drains
    void run();
    // TODO [Member 1]: advances one cycle, returns false when finished
    bool step();
    // TODO [Member 1]
    void printTimingTable() const;
    // TODO [Member 1]
    void printMetrics() const;
    // TODO [Member 1]
    double getIPC() const;
    // TODO [Member 1]
    double getMispredictionRate() const;

private:
    vector<ReservationStation> reservationStations;
    array<ROBEntry, ROB_SIZE> ROB{};

    // ================= ISSUE + COMMIT + ROB =================
    // TODO [Member 1]: issues the instruction at pc if an RS and a ROB slot are free
    bool issue();
    // TODO [Member 1]
    FU fuTypeOf(Op op) const;
    // TODO [Member 1]: returns the RS index, or -1 if none is free
    int findFreeRS(FU type) const;
    // TODO [Member 1]: reads the register status table, then the ROB, then the register file
    void readOperand(int reg, uint16_t& value, int& tag) const;
    // TODO [Member 1]: returns the new ROB index
    int allocateROB(const Instruction& inst, int instrIdx);
    // TODO [Member 1]
    bool robFull() const;
    // TODO [Member 1]
    bool robEmpty() const;
    // TODO [Member 1]
    int nextROBIdx(int idx) const;
    // TODO [Member 1]: true if robA is older than robB (relative to head)
    bool isOlder(int robA, int robB) const;
    // TODO [Member 1]: retires the head entry; handles BEQ misprediction and RET/CALL redirect
    void commit();
    // TODO [Member 1]: multi-cycle store write to memory at commit
    void commitStore(ROBEntry& entry);
    // TODO [Member 1]: squashes all entries younger than the branch, clears RS and regStatus, redirects pc
    void flushPipeline(int branchRobIdx, uint16_t correctPC);

    // ================= EXECUTE + WRITE (CDB) =================
    // TODO [Member 2]: for each busy RS, starts or advances execution
    void execute();
    bool operandsReady(const ReservationStation& station) const;
    // TODO [Member 2]
    void advanceExecution(int rsIdx);
    uint16_t computeALU(Op op, uint16_t a, uint16_t b) const;
    uint16_t computeEffectiveAddress(uint16_t base, int16_t offset) const;
    // TODO [Member 2]: a load may read memory only when all older stores have known addresses
    bool loadCanProceed(int loadRobIdx, uint16_t addr) const;
    // TODO [Member 2]: if an older store matches the address, takes its value
    bool forwardFromStore(int loadRobIdx, uint16_t addr, uint16_t& value) const;
    void resolveBranch(int rsIdx);
    // TODO [Member 2]: picks finished RS entries, writes results into the ROB, calls broadcast()
    void writeBack();
    void broadcast(int robIdx, uint16_t value);
    void freeRS(int rsIdx);
};

bool Simulator::operandsReady(const ReservationStation& station) const {
    return station.Qj == -1 && station.Qk == -1;
}

uint16_t Simulator::computeALU(Op op, uint16_t a, uint16_t b) const {
    switch (op) {
        case Op::ADD:
            return a + b;
        case Op::SUB:
            return a - b;
        case Op::NOR:
            return ~(a | b);
        case Op::MUL:
            return static_cast<uint32_t>(a) * static_cast<uint32_t>(b);
        default:
            throw invalid_argument("ADD, SUB, NOR, or MUL Only");
    }
}

uint16_t Simulator::computeEffectiveAddress(uint16_t base, int16_t offset) const {
    return base + offset;
}

void Simulator::resolveBranch(int rsIdx) {
    const ReservationStation& station = reservationStations[rsIdx];
    ROBEntry& entry = ROB[station.dest];
    entry.taken = (station.Vj == station.Vk) ? true : false;
    entry.target = station.pc + 1 + station.imm;
}

void Simulator::broadcast(int robIdx, uint16_t value) {
    for (ReservationStation& station : reservationStations) {
        if (!station.busy) {
            continue;
        }

        if (station.Qj == robIdx) {
            station.Vj = value;
            station.Qj = -1;
        }

        if (station.Qk == robIdx) {
            station.Vk = value;
            station.Qk = -1;
        }
    }
}

void Simulator::freeRS(int rsIdx) {
    reservationStations[rsIdx] = ReservationStation{};
}

int main() {

}
