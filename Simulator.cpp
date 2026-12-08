#include <iostream>
#include <fstream>
#include <limits>
#include <iomanip>
#include <algorithm>
#include <vector>
#include <array>
#include <charconv>
#include <cstdint>
#include <stdexcept>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
using namespace std;

constexpr int REG_COUNT = 8;
constexpr int MEM_WORDS = 1 << 16;
constexpr int ROB_SIZE = 8;

enum class Op // Supported Operations
{
    LOAD,
    STORE,
    BEQ,
    CALL,
    RET,
    ADD,
    SUB,
    NOR,
    MUL
};
enum class FU // Functional Units
{
    LOAD,
    STORE,
    BEQ,
    CALL_RET,
    ADD_SUB,
    NOR,
    MUL
};

struct FUConfig
{
    int numRS;
    int execCycles; // for LOAD/STORE: address calc only
    int memCycles;  // LOAD: read at execute; STORE: write at commit
};

// order matches enum FU
const array<FUConfig, 7> CONFIG = {{
    {2, 2, 2}, // LOAD
    {1, 2, 2}, // STORE
    {2, 1, 0}, // BEQ
    {1, 1, 0}, // CALL/RET
    {2, 2, 0}, // ADD/SUB
    {1, 1, 0}, // NOR
    {1, 12, 0} // MUL
}};

struct Instruction
{
    Op op;
    int rA = 0, rB = 0, rC = 0;
    int16_t imm = 0; // LOAD/STORE offset, BEQ offset, or CALL target
    int issue = -1, execStart = -1, execEnd = -1, write = -1, commit = -1;
    bool branchTaken = false;
};

struct ReservationStation
{
    bool busy = false;
    Op op;
    uint16_t Vj = 0, Vk = 0; // operand values
    int Qj = -1, Qk = -1;    // ROB tag producing the operand; -1 = ready
    int dest = -1;           // ROB index that receives the result
    int16_t imm = 0;         // load/store offset, BEQ offset, CALL label
    uint16_t A = 0;          // effective address for LW/SW
    uint16_t pc = 0;         // this instruction's PC
    int cyclesLeft = 0;
    bool executing = false, done = false;
    bool addressComputed = false;
    uint16_t result = 0;
};

struct Memory
{
    vector<int16_t> Mem = vector<int16_t>(MEM_WORDS); // one word for each 16-bit address

    void load_data_into_mem(uint16_t address, int16_t data)
    {
        Mem[address] = data;
    }
};

struct ROBEntry
{
    bool ready = false, busy = false;
    Op op;
    int dest = -1;             // register index for R-Type
    uint16_t addr = 0;         // store address
    bool addressReady = false; //  true when store is ready
    uint16_t result;           // result or store data
    int storeCycles = 0;       // cycles spent writing the store to memory
    bool taken = false;        // Branch outcome
    uint16_t target = 0;
    int instrIdx = -1; // linking back to timing table
};

class Simulator
{
    vector<Instruction> program;
    vector<Instruction> timingHistory; // To track the timing history of each instruction
    Memory memory;
    uint16_t startAddress = 0;
    uint16_t pc = 0; // we start at address zero for pc
    array<FUConfig, 7> fuConfig;
    vector<ReservationStation> RS;
    array<ROBEntry, ROB_SIZE> ROB{};
    int robHead = 0;                     // oldest entry awaiting commit when the ROB has entries
    int robTail = 0;                     // slot for the next allocation when the ROB has space
    array<int16_t, REG_COUNT> regFile{}; // committed values for R0 through R7
    array<int, REG_COUNT> RegStatusTable;
    int cycle = 0; // program starts at cycle 0

public:
    // ================= SETUP, I/O, REPORTING =================
    Simulator(const array<FUConfig, 7> &config = CONFIG);
    void setStartAddress(uint16_t addr); // addr will be provided by the user
    bool parseInstruction(const string &line, Instruction &out, string *targetLabel = nullptr);
    bool loadProgram(const string &fileName, string *diagnostic = nullptr);
    void loadProgram(istream &input, const string &source, bool interactive = false);
    void addInstruction(const Instruction &inst); // adds the instruction to the program
    void loadData(uint16_t addr, uint16_t value);
    void run(int cycleLimit = 0);
    bool step();
    void printTimingTable() const;
    void printMetrics() const;
    void printJson() const;
    double getIPC() const;
    double getMispredictionRate() const; // fraction of committed BEQs that were taken

private:
    bool isFinished() const;
    size_t committedCount() const;
    struct BranchCounts
    {
        size_t branches = 0, mispredictions = 0;
        double rate() const { return branches ? static_cast<double>(mispredictions) / branches : 0.0; }
    };
    BranchCounts countBranches() const;

    // ================= ISSUE + COMMIT + ROB =================
    bool issue();
    FU fuTypeOf(Op op) const;                                   // Returns the type of the functional unit based on the operation
    int findFreeRS(FU type) const;                              // returns the RS index, or -1 if none is free
    void readOperand(int reg, uint16_t &value, int &tag) const; // reads the register status table, then the ROB, then the register file
    int allocateROB(const Instruction &inst, int instrIdx);     // Returns the new ROB index.
    bool robFull() const;                                       // Checks if the ROB is full
    bool robEmpty() const;                                      // Checks if the ROB is empty
    int nextROBIdx(int idx) const;
    bool isOlder(int robA, int robB) const;                   // True if robA is older than robB relative to the head.
    void commit();                                            // commit the oldest instruction when it is ready
    bool commitStore(ROBEntry &entry);                        // return true when the store finishes writing to memory
    void flushPipeline(int branchRobIdx, uint16_t correctPC); // clear younger instructions and restart at the target

    // ================= EXECUTE + WRITE (CDB) =================
    void execute();
    bool operandsReady(const ReservationStation &station) const;
    void advanceExecution(int rsIdx);
    uint16_t computeALU(Op op, uint16_t a, uint16_t b) const;
    uint16_t computeEffectiveAddress(uint16_t base, int16_t offset) const;
    bool loadCanProceed(int loadRobIdx) const;
    bool forwardFromStore(int loadRobIdx, uint16_t addr, uint16_t &value) const;
    void resolveBranch(int rsIdx);
    void writeBack();
    void broadcast(int robIdx, uint16_t value);
    void freeRS(int rsIdx);
};

Simulator::Simulator(const array<FUConfig, 7> &config) : fuConfig(config) // Creates 10 reservation stations
{
    int stationCount = 0;
    for (const FUConfig &unit : fuConfig)
    {
        if (unit.numRS < 0 || unit.numRS > numeric_limits<int>::max() - stationCount)
            throw invalid_argument("Reservation station count is out of range");
        stationCount += unit.numRS;
    }
    RS.resize(stationCount);
    RegStatusTable.fill(-1);
}

void Simulator::setStartAddress(uint16_t addr)
{
    startAddress = addr;
    pc = addr;
}

namespace
{
    const string labelStart = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_";
    const string labelChars = labelStart + "0123456789";

    bool isLabel(const string &name)
    {
        return !name.empty() && labelStart.find(name.front()) != string::npos &&
               name.find_first_not_of(labelChars) == string::npos;
    }
}

bool Simulator::parseInstruction(const string &line, Instruction &out, string *targetLabel)
{
    static const unordered_map<string, Op> operations = {
        {"LOAD", Op::LOAD}, {"STORE", Op::STORE}, {"BEQ", Op::BEQ}, {"CALL", Op::CALL}, {"RET", Op::RET}, {"ADD", Op::ADD}, {"SUB", Op::SUB}, {"NOR", Op::NOR}, {"MUL", Op::MUL}}; // The set of accepted operations in the project description

    istringstream iss(line);
    string mnemonic; // to take the operation from the line
    if (!(iss >> mnemonic))
        return false;

    const auto operation = operations.find(mnemonic);
    if (operation == operations.end())
        return false;

    auto readRegister = [&](int &reg)
    {
        char prefix, digit;
        if (!(iss >> prefix) || (prefix != 'R' && prefix != 'r') || !iss.get(digit))
            return false;
        if (digit < '0' || digit >= '0' + REG_COUNT)
            return false;
        reg = digit - '0';
        return true;
    };
    auto consume = [&](char expected)
    {
        char actual;
        return (iss >> actual) && actual == expected;
    };

    Instruction parsed{};
    parsed.op = operation->second;
    auto readTarget = [&]() -> bool
    {
        iss >> ws;
        if (targetLabel && labelStart.find(static_cast<char>(iss.peek())) != string::npos)
            return (iss >> *targetLabel) && isLabel(*targetLabel);
        return static_cast<bool>(iss >> parsed.imm);
    };
    if (targetLabel)
        targetLabel->clear();
    switch (parsed.op)
    {
    case Op::LOAD:
    case Op::STORE:
        if (!readRegister(parsed.rA) || !consume(',') || !(iss >> parsed.imm) ||
            parsed.imm < -16 || parsed.imm > 15 || !consume('(') ||
            !readRegister(parsed.rB) || !consume(')')) // Correct 5-bit immediate values and making sure the format is correct
            return false;
        break;
    case Op::BEQ:
        if (!readRegister(parsed.rA) || !consume(',') || !readRegister(parsed.rB) ||
            !consume(',') || !readTarget())
            return false;
        break;
    case Op::CALL:
        if (!readTarget() || parsed.imm < -64 || parsed.imm > 63)
            return false;
        break;
    case Op::RET:
        break;
    case Op::ADD:
    case Op::SUB:
    case Op::NOR:
    case Op::MUL:
        if (!readRegister(parsed.rA) || !consume(',') || !readRegister(parsed.rB) ||
            !consume(',') || !readRegister(parsed.rC))
            return false;
        break;
    }

    if (!(iss >> ws).eof())
        return false;
    out = parsed;
    return true;
}

void Simulator::addInstruction(const Instruction &inst)
{
    program.push_back(inst);
}

void Simulator::loadData(uint16_t addr, uint16_t value)
{
    memory.load_data_into_mem(addr, static_cast<int16_t>(value));
}

void Simulator::run(int cycleLimit)
{
    while (step())
    {
        if (cycleLimit > 0 && cycle >= cycleLimit)
            throw runtime_error("Exceeded " + to_string(cycleLimit) + " cycles (infinite loop?)");
    }
}

bool Simulator::isFinished() const
{
    const uint16_t index = static_cast<uint16_t>(pc - startAddress);
    return index >= program.size() && robEmpty();
}

bool Simulator::step()
{
    if (isFinished())
        return false; // an empty program takes zero cycles

    ++cycle;
    // work backwards so an instruction issued this cycle starts executing next cycle at the earliest
    commit();
    writeBack();
    execute();
    issue();

    return !isFinished(); // the last commit counts as a cycle
}

static string formatInstruction(const Instruction &inst)
{
    static const array<const char *, 9> mnemonics = {
        "LOAD", "STORE", "BEQ", "CALL", "RET", "ADD", "SUB", "NOR", "MUL"};
    ostringstream assembly;
    assembly << mnemonics.at(static_cast<size_t>(inst.op));
    switch (inst.op)
    {
    case Op::LOAD:
    case Op::STORE:
        assembly << " R" << inst.rA << ", " << inst.imm << "(R" << inst.rB << ')';
        break;
    case Op::BEQ:
        assembly << " R" << inst.rA << ", R" << inst.rB << ", " << inst.imm;
        break;
    case Op::CALL:
        assembly << ' ' << inst.imm;
        break;
    case Op::RET:
        break;
    case Op::ADD:
    case Op::SUB:
    case Op::NOR:
    case Op::MUL:
        assembly << " R" << inst.rA << ", R" << inst.rB << ", R" << inst.rC;
        break;
    }
    return assembly.str();
}

void Simulator::printTimingTable() const
{
    auto stage = [](int timestamp)
    {
        return timestamp < 0 ? string("-") : to_string(timestamp);
    };

    auto printRow = [](const string &instruction, const string &issue, const string &start,
                       const string &end, const string &write, const string &commit)
    {
        ostringstream line;
        line << left << setw(24) << instruction << setw(8) << issue << setw(14) << start
             << setw(14) << end << setw(8) << write << commit << '\n';
        cout << line.str();
    };
    printRow("Instruction", "Issue", "Exec start", "Exec end", "Write", "Commit");
    for (const Instruction &inst : timingHistory)
    {
        printRow(formatInstruction(inst), stage(inst.issue), stage(inst.execStart), stage(inst.execEnd),
                 stage(inst.write), stage(inst.commit));
    }
}

size_t Simulator::committedCount() const
{
    return count_if(timingHistory.begin(), timingHistory.end(),
                    [](const Instruction &inst)
                    { return inst.commit >= 0; });
}

double Simulator::getIPC() const
{
    return cycle == 0 ? 0.0 : static_cast<double>(committedCount()) / cycle;
}

Simulator::BranchCounts Simulator::countBranches() const
{
    BranchCounts counts;
    for (const Instruction &inst : timingHistory)
    {
        if (inst.op == Op::BEQ && inst.commit >= 0)
        {
            ++counts.branches;
            if (inst.branchTaken) // BEQ is always predicted not taken
                ++counts.mispredictions;
        }
    }
    return counts;
}

double Simulator::getMispredictionRate() const
{
    return countBranches().rate();
}

void Simulator::printMetrics() const
{
    ostringstream report;
    report << "Total execution time: " << cycle << " cycles\n"
           << fixed << setprecision(2) << "IPC: " << getIPC() << '\n'
           << "Branch misprediction percentage: " << 100.0 * getMispredictionRate() << "%\n";
    cout << report.str();
}

void Simulator::printJson() const
{
    auto stage = [](int timestamp)
    { return timestamp < 0 ? string("null") : to_string(timestamp); };
    cout << "{\"ok\":true,\"timing\":[";
    size_t committed = 0;
    for (const Instruction &inst : timingHistory)
    {
        if (inst.commit < 0)
            continue;
        if (committed)
            cout << ',';
        // formatInstruction emits only ISA tokens, punctuation and decimal integers.
        cout << "{\"idx\":" << ++committed << ",\"text\":\"" << formatInstruction(inst)
             << "\",\"issue\":" << stage(inst.issue) << ",\"execStart\":" << stage(inst.execStart)
             << ",\"execEnd\":" << stage(inst.execEnd) << ",\"write\":" << stage(inst.write)
             << ",\"commit\":" << stage(inst.commit) << '}';
    }
    const BranchCounts counts = countBranches();
    cout << "],\"totalCycles\":" << cycle << ",\"committed\":" << committed
         << setprecision(numeric_limits<double>::max_digits10) << ",\"ipc\":" << getIPC()
         << ",\"branches\":" << counts.branches << ",\"mispredictions\":" << counts.mispredictions
         << ",\"mispredictionPct\":" << 100.0 * counts.rate() << "}\n";
}

bool Simulator::issue()
{
    const uint16_t index = static_cast<uint16_t>(pc - startAddress); // compute the index of the instruction to be issued
    if (index >= program.size())
        return false;

    const Instruction &inst = program[index];
    const int rsIdx = findFreeRS(fuTypeOf(inst.op));
    if (rsIdx == -1 || robFull()) // keep pc here so we can try again next cycle
        return false;

    const int instrIdx = static_cast<int>(timingHistory.size()); // index of the row we are about to add
    timingHistory.push_back(inst);                               // each pass through a loop gets its own timing row
    timingHistory.back().issue = cycle;                          // save the issue cycle in the copy

    auto &station = RS[rsIdx];
    station = ReservationStation{}; // clear the old operands, tags and execution flags
    station.busy = true;            // reserve this station for the instruction
    station.op = inst.op;
    station.imm = inst.imm;
    station.pc = pc; // save this instruction's address before advancing pc

    int destReg = -1; // STORE, BEQ and RET do not write a register
    switch (inst.op)
    {
    case Op::ADD:
    case Op::SUB:
    case Op::NOR:
    case Op::MUL:
        readOperand(inst.rB, station.Vj, station.Qj);
        readOperand(inst.rC, station.Vk, station.Qk);
        destReg = inst.rA;
        break;
    case Op::LOAD:
        readOperand(inst.rB, station.Vj, station.Qj); // base address
        destReg = inst.rA;
        break;
    case Op::STORE:
        readOperand(inst.rB, station.Vj, station.Qj); // base address
        readOperand(inst.rA, station.Vk, station.Qk); // data to store
        break;
    case Op::BEQ:
        readOperand(inst.rA, station.Vj, station.Qj);
        readOperand(inst.rB, station.Vk, station.Qk);
        break;
    case Op::CALL:
        destReg = 1; // CALL saves the return address in R1
        break;
    case Op::RET:
        readOperand(1, station.Vj, station.Qj); // return address from R1
        break;
    }

    // read the sources first so an instruction like ADD R1, R1, R2 gets the previous R1
    const int robIdx = allocateROB(inst, instrIdx);
    ROB[robIdx].dest = (destReg == 0) ? -1 : destReg; // R0 always stays zero
    station.dest = robIdx;                            // ROB entry that will get the result
    if (destReg > 0)
        RegStatusTable[destReg] = robIdx;
    pc = pc + 1;
    return true;
}

FU Simulator::fuTypeOf(Op op) const // return the type of the functional unit based on the operation
{
    switch (op)
    {
    case Op::LOAD:
        return FU::LOAD;
    case Op::STORE:
        return FU::STORE;
    case Op::BEQ:
        return FU::BEQ;
    case Op::CALL:
    case Op::RET:
        return FU::CALL_RET;
    case Op::NOR:
        return FU::NOR;
    case Op::MUL:
        return FU::MUL;
    case Op::ADD:
    case Op::SUB:
        return FU::ADD_SUB;
    }
    throw std::invalid_argument("Unknown opcode"); // In case of unknown ops
}

int Simulator::findFreeRS(FU type) const
{
    // Each unit's stations occupy a contiguous range in FU order.
    int first = 0; // index of the first station for the current unit type
    for (size_t unit = 0; unit < fuConfig.size(); ++unit)
    {
        const int end = first + fuConfig[unit].numRS; // one past the last station for this type
        if (static_cast<FU>(unit) == type)
        {
            // search only this type's stations and return the first free one
            for (int i = first; i < end && i < static_cast<int>(RS.size()); ++i)
            {
                if (!RS[i].busy)
                    return i;
            }
            break; // no free station of this type, so we can stop looking
        }
        first = end; // the next type's stations start here
    }
    return -1;
}

void Simulator::readOperand(int reg, uint16_t &value, int &tag) const
{
    const int producer = RegStatusTable[reg];
    tag = -1;
    if (producer == -1)
        value = static_cast<uint16_t>(regFile[reg]);
    else if (ROB[producer].ready)
        value = ROB[producer].result;
    else
    {
        value = 0;
        tag = producer;
    }
}

int Simulator::allocateROB(const Instruction &inst, int instrIdx)
{
    const int robIdx = robTail;
    ROBEntry &entry = ROB[robIdx];
    if (entry.busy)
        throw logic_error("Cannot allocate an occupied ROB entry");

    entry = ROBEntry{};
    entry.busy = true;
    entry.op = inst.op;
    entry.instrIdx = instrIdx;
    robTail = nextROBIdx(robIdx);
    return robIdx;
}

int Simulator::nextROBIdx(int idx) const
{
    return (idx + 1) % ROB_SIZE;
}

bool Simulator::isOlder(int robA, int robB) const
{
    const int distanceA = (robA - robHead + ROB_SIZE) % ROB_SIZE;
    const int distanceB = (robB - robHead + ROB_SIZE) % ROB_SIZE;
    return distanceA < distanceB;
}

void Simulator::commit()
{
    ROBEntry &entry = ROB[robHead];
    if (!entry.busy || !entry.ready)
        return;

    if (entry.op == Op::STORE && !commitStore(entry))
        return; // keep the store at the head until the memory write finishes

    if (entry.dest > 0)
    {
        regFile[entry.dest] = static_cast<int16_t>(entry.result);
        if (RegStatusTable[entry.dest] == robHead) // a younger instruction may also write this register
            RegStatusTable[entry.dest] = -1;
    }

    if ((entry.op == Op::BEQ && entry.taken) || entry.op == Op::CALL || entry.op == Op::RET)
        flushPipeline(robHead, entry.target);

    timingHistory[entry.instrIdx].commit = cycle;
    entry = ROBEntry{};
    robHead = nextROBIdx(robHead);
}

bool Simulator::commitStore(ROBEntry &entry)
{
    ++entry.storeCycles;
    if (entry.storeCycles < fuConfig[static_cast<int>(FU::STORE)].memCycles)
        return false;

    memory.load_data_into_mem(entry.addr, static_cast<int16_t>(entry.result));
    return true;
}

void Simulator::flushPipeline(int branchRobIdx, uint16_t correctPC)
{
    for (int rsIdx = 0; rsIdx < static_cast<int>(RS.size()); ++rsIdx)
    {
        if (RS[rsIdx].busy && isOlder(branchRobIdx, RS[rsIdx].dest))
            freeRS(rsIdx);
    }

    const int firstYounger = nextROBIdx(branchRobIdx);
    for (int idx = firstYounger; idx != robTail; idx = nextROBIdx(idx))
        ROB[idx] = ROBEntry{};

    // The branch is committing, so every pending register tag can be cleared.
    RegStatusTable.fill(-1);
    robTail = firstYounger;
    pc = correctPC;
}

bool Simulator::robFull() const
{
    bool full = true;
    for (auto &robentry : ROB) // loop over all entries. If one of them is not busy, it is not full.
    {
        if (robentry.busy == false)
        {
            full = false;
        }
    }
    return full;
}

bool Simulator::robEmpty() const
{
    bool empty = true;
    for (auto &robentry : ROB) // loop over all entries. If one of them is busy, it is not empty.
    {
        if (robentry.busy == true)
        {
            empty = false;
        }
    }
    return empty;
}

uint16_t Simulator::computeALU(Op op, uint16_t a, uint16_t b) const
{
    switch (op)
    {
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

uint16_t Simulator::computeEffectiveAddress(uint16_t base, int16_t offset) const
{
    return base + offset;
}

void Simulator::execute()
{
    for (int rsIdx = 0; rsIdx < static_cast<int>(RS.size()); ++rsIdx)
    {
        const ReservationStation &station = RS[rsIdx];
        if (!station.busy || station.done)
            continue;

        if (station.executing || operandsReady(station))
            advanceExecution(rsIdx);
    }
}

bool Simulator::operandsReady(const ReservationStation &station) const
{
    return station.Qj == -1 && station.Qk == -1;
}

void Simulator::advanceExecution(int rsIdx)
{
    ReservationStation &station = RS[rsIdx];
    ROBEntry &entry = ROB[station.dest];
    Instruction &timing = timingHistory[entry.instrIdx];

    if (!station.executing)
    {
        station.executing = true;
        timing.execStart = cycle;
        station.cyclesLeft = fuConfig[static_cast<int>(fuTypeOf(station.op))].execCycles;
    }

    // Start the load's data access after address calculation and store checks.
    if (station.op == Op::LOAD && station.addressComputed && station.cyclesLeft == 0)
    {
        if (!loadCanProceed(station.dest))
            return;

        if (!forwardFromStore(station.dest, station.A, station.result))
        {
            station.result = static_cast<uint16_t>(memory.Mem[station.A]);
            station.cyclesLeft = fuConfig[static_cast<int>(FU::LOAD)].memCycles;
        }
    }

    if (station.cyclesLeft > 0)
        --station.cyclesLeft;
    if (station.cyclesLeft > 0)
        return;

    switch (station.op)
    {
    case Op::LOAD:
        if (!station.addressComputed)
        {
            station.A = computeEffectiveAddress(station.Vj, station.imm);
            station.addressComputed = true;
            return;
        }
        break;
    case Op::STORE:
        entry.addr = computeEffectiveAddress(station.Vj, station.imm);
        entry.result = station.Vk;
        entry.addressReady = true;
        break;
    case Op::BEQ:
        resolveBranch(rsIdx);
        break;
    case Op::CALL:
        station.result = station.pc + 1;
        entry.target = station.imm;
        break;
    case Op::RET:
        entry.target = station.Vj;
        break;
    case Op::ADD:
    case Op::SUB:
    case Op::NOR:
    case Op::MUL:
        station.result = computeALU(station.op, station.Vj, station.Vk);
        break;
    }

    station.executing = false;
    station.done = true;
    timing.execEnd = cycle;
}

bool Simulator::loadCanProceed(int loadRobIdx) const
{
    for (int robIdx = 0; robIdx < ROB_SIZE; ++robIdx)
    {
        const ROBEntry &entry = ROB[robIdx];
        if (entry.busy && entry.op == Op::STORE && !entry.addressReady &&
            isOlder(robIdx, loadRobIdx))
            return false;
    }

    return true;
}

bool Simulator::forwardFromStore(int loadRobIdx, uint16_t addr, uint16_t &value) const
{
    int matchingStore = -1;
    for (int robIdx = 0; robIdx < ROB_SIZE; ++robIdx)
    {
        const ROBEntry &entry = ROB[robIdx];
        if (!entry.busy || entry.op != Op::STORE || !entry.addressReady ||
            entry.addr != addr || !isOlder(robIdx, loadRobIdx))
            continue;

        if (matchingStore == -1 || isOlder(matchingStore, robIdx))
            matchingStore = robIdx;
    }

    if (matchingStore == -1)
        return false;

    value = ROB[matchingStore].result;
    return true;
}

void Simulator::resolveBranch(int rsIdx)
{
    const ReservationStation &station = RS[rsIdx];
    ROBEntry &entry = ROB[station.dest];
    entry.taken = station.Vj == station.Vk;
    timingHistory[entry.instrIdx].branchTaken = entry.taken;
    entry.target = station.pc + 1 + station.imm;
}

void Simulator::writeBack()
{
    int resultStation = -1;
    for (int rsIdx = 0; rsIdx < static_cast<int>(RS.size()); ++rsIdx)
    {
        const ReservationStation &station = RS[rsIdx];
        if (!station.busy || !station.done)
            continue;

        ROBEntry &entry = ROB[station.dest];
        if (entry.dest > 0)
        {
            // Give the single CDB to the oldest finished register result.
            if (resultStation == -1 || entry.instrIdx < ROB[RS[resultStation].dest].instrIdx)
                resultStation = rsIdx;
            continue;
        }

        // Stores and branches already saved their data during execution.
        entry.ready = true;
        timingHistory[entry.instrIdx].write = cycle;
        freeRS(rsIdx);
    }

    if (resultStation == -1)
        return;

    const ReservationStation &station = RS[resultStation];
    ROBEntry &entry = ROB[station.dest];
    entry.result = station.result;
    entry.ready = true;
    timingHistory[entry.instrIdx].write = cycle;
    broadcast(station.dest, entry.result);
    freeRS(resultStation);
}

void Simulator::broadcast(int robIdx, uint16_t value)
{
    for (ReservationStation &station : RS)
    {
        if (!station.busy)
        {
            continue;
        }

        if (station.Qj == robIdx)
        {
            station.Vj = value;
            station.Qj = -1;
        }

        if (station.Qk == robIdx)
        {
            station.Vk = value;
            station.Qk = -1;
        }
    }
}

void Simulator::freeRS(int rsIdx)
{
    RS[rsIdx] = ReservationStation{};
}

namespace
{
    bool decimalInRange(const string &text, int minimum, int maximum, int &value)
    {
        istringstream input(text);
        return (input >> value) && (input >> ws).eof() && value >= minimum && value <= maximum;
    }

    bool bridgeNumber(const string &text, int minimum, int maximum, int &value)
    {
        if (text.empty())
            return false;
        const size_t prefix = (text.front() == '-' || text.front() == '+') ? 1 : 0;
        if (text.compare(prefix, 2, "0x") != 0 && text.compare(prefix, 2, "0X") != 0)
            return decimalInRange(text, minimum, maximum, value);
        unsigned magnitude;
        const char *end = text.data() + text.size();
        const auto parsed = from_chars(text.data() + prefix + 2, end, magnitude, 16);
        if (parsed.ec != errc{} || parsed.ptr != end || magnitude > 65535)
            return false;
        value = static_cast<int>(magnitude);
        if (text.front() == '-')
            value = -value;
        return value >= minimum && value <= maximum;
    }

    string linePrefix(const string &source, size_t number)
    {
        return (source.empty() ? "Line " : source + ", line ") + to_string(number) + ": ";
    }

    string trim(const string &text)
    {
        const auto first = text.find_first_not_of(" \t\r");
        return first == string::npos ? "" : text.substr(first, text.find_last_not_of(" \t\r") - first + 1);
    }

    void runJson(const char *filename)
    {
        ifstream input(filename);
        if (!input)
            throw runtime_error("Cannot open simulation input file");
        Simulator simulator;
        bool started = false;
        string line;
        while (getline(input, line))
        {
            istringstream record(line);
            string directive, a, b, extra;
            if (record >> directive)
            {
                int address, value;
                if (!started)
                {
                    if (directive != "START" || !(record >> a) || (record >> extra) ||
                        !bridgeNumber(a, 0, MEM_WORDS - 1, address))
                        throw runtime_error("Expected START followed by an address in 0..65535");
                    simulator.setStartAddress(static_cast<uint16_t>(address));
                    started = true;
                }
                else if (directive == "DATA")
                {
                    if (!(record >> a >> b) || (record >> extra) ||
                        !bridgeNumber(a, 0, MEM_WORDS - 1, address) || !bridgeNumber(b, -32768, 65535, value))
                        throw runtime_error("Expected DATA with an address in 0..65535 and a value in -32768..65535");
                    simulator.loadData(static_cast<uint16_t>(address), static_cast<uint16_t>(value));
                }
                else if (directive == "PROGRAM" && !(record >> extra))
                {
                    simulator.loadProgram(input, "");
                    simulator.run(100000);
                    simulator.printJson();
                    return;
                }
                else
                    throw runtime_error("Expected DATA or PROGRAM");
            }
        }
        if (input.bad())
            throw runtime_error("Could not read simulation input");
        throw runtime_error("Expected a PROGRAM section with at least one instruction");
    }

    template <typename ReadRecord>
    void readRecords(istream &input, const string &source, bool interactive, ReadRecord readRecord)
    {
        string line;
        for (size_t number = 1; getline(input, line); ++number)
        {
            if (interactive && line.find_first_not_of(" \t\r") == string::npos)
                break;
            if (!source.empty()) // console files support comments; the JSON editor uses strict assembly
                line = line.substr(0, line.find_first_of("#;"));
            if (line.find_first_not_of(" \t\r") == string::npos)
                continue;
            if (!readRecord(line, number))
                throw runtime_error(linePrefix(source, number) +
                                    (source.empty() ? "Invalid instruction or operands" : "invalid input: " + line));
        }
        if (input.bad())
            throw runtime_error("Could not read " + (source.empty() ? "program" : source));
    }
}

bool Simulator::loadProgram(const string &fileName, string *diagnostic)
{
    try
    {
        ifstream file(fileName);
        if (!file)
            throw runtime_error("Cannot open program file: " + fileName);
        loadProgram(file, fileName);
        return true;
    }
    catch (const runtime_error &error)
    {
        if (diagnostic)
            *diagnostic = error.what();
        return false;
    }
}

void Simulator::loadProgram(istream &input, const string &source, bool interactive)
{
    struct Reference
    {
        size_t index, line;
        string name;
    };
    vector<Instruction> assembled;
    unordered_map<string, uint16_t> labels;
    vector<Reference> references;

    readRecords(input, source, interactive, [&](string line, size_t number)
    {
        const auto colon = line.find(':');
        if (colon != string::npos)
        {
            const string name = trim(line.substr(0, colon));
            if (!isLabel(name))
                throw runtime_error(linePrefix(source, number) + "Invalid label name");
            const auto address = static_cast<uint16_t>(startAddress + assembled.size());
            if (!labels.emplace(name, address).second)
                throw runtime_error(linePrefix(source, number) + "Duplicate label: " + name);
            line = trim(line.substr(colon + 1));
            if (line.empty())
                return true;
        }
        if (assembled.size() == MEM_WORDS)
            throw runtime_error(linePrefix(source, number) + "Program exceeds the 65536-word address space");
        Instruction inst{};
        string target;
        if (!parseInstruction(line, inst, &target))
            return false;
        if (!target.empty())
            references.push_back({assembled.size(), number, target});
        assembled.push_back(inst);
        return true;
    });
    if (source.empty() && assembled.empty())
        throw runtime_error("Expected a PROGRAM section with at least one instruction");
    if (!source.empty() && !interactive && assembled.size() == MEM_WORDS)
        throw runtime_error(source + ": program fills all 65536 words and cannot exit by advancing the PC");

    // All labels are known now, including forward references and addresses that wrap past 65535.
    for (const Reference &ref : references)
    {
        const auto target = labels.find(ref.name);
        if (target == labels.end())
            throw runtime_error(linePrefix(source, ref.line) + "Undefined label: " + ref.name);
        Instruction &inst = assembled[ref.index];
        uint16_t bits = target->second;
        if (inst.op == Op::BEQ)
            bits = static_cast<uint16_t>(bits - (startAddress + static_cast<int>(ref.index) + 1));
        const int immediate = bits >= MEM_WORDS / 2 ? static_cast<int>(bits) - MEM_WORDS : bits;
        if (inst.op == Op::CALL && (immediate < -64 || immediate > 63))
            throw runtime_error(linePrefix(source, ref.line) + "CALL target " + ref.name +
                                " is outside the signed 7-bit address range (-64..63)");
        inst.imm = static_cast<int16_t>(immediate);
    }
    program = std::move(assembled);
}

int main(int argc, char **argv)
{
    const string usage = "Usage: simulator [program.asm [start_address [memory.data|-]]]\n"
                         "       simulator --json input_file\n"
                         "The start address defaults to 0. With no arguments, enter a file path\n"
                         "or a decimal starting address for manual instruction and memory entry.\n";
    if (argc >= 2 && string(argv[1]) == "--json")
    {
        try
        {
            if (argc != 3)
                throw runtime_error("Expected --json followed by one input file");
            runJson(argv[2]);
        }
        catch (const runtime_error &error)
        {
            // Bridge diagnostics are fixed, single-line messages with optional line numbers.
            cout << "{\"ok\":false,\"error\":" << quoted(error.what()) << "}\n";
        }
        return 0;
    }
    if (argc == 2 && string(argv[1]) == "--help")
    {
        cout << usage;
        return 0;
    }
    if (argc > 4)
    {
        cerr << usage;
        return 1;
    }

    try
    {
        Simulator simulator;
        string fileName;
        string startText = argc >= 3 ? argv[2] : "0";
        bool manual = false;
        if (argc == 1)
        {
            cout << "Assembly file path (or starting address for manual entry):\n";
            string answer;
            getline(cin, answer);
            answer = trim(answer);
            if (answer.empty())
                throw runtime_error("An assembly file path or starting address is required");
            if (answer.find_first_not_of("+-0123456789") == string::npos)
            {
                manual = true;
                startText = answer;
            }
            else
                fileName = answer;
        }
        else
            fileName = argv[1];
        int start;
        if (!decimalInRange(startText, 0, MEM_WORDS - 1, start))
            throw runtime_error("Starting address must be a decimal integer in 0..65535");
        simulator.setStartAddress(static_cast<uint16_t>(start));

        if (manual)
        {
            cout << "Enter one instruction per line. Finish with a blank line.\n";
            simulator.loadProgram(cin, "program", true);
        }
        else
        {
            string diagnostic;
            if (!simulator.loadProgram(fileName, &diagnostic))
                throw runtime_error(diagnostic);
        }

        if (manual || argc == 4)
        {
            ifstream dataFile;
            const bool useStdin = manual || string(argv[3]) == "-";
            if (manual)
                cout << "Enter one memory address and value per line. Finish with a blank line.\n";
            else if (!useStdin)
            {
                dataFile.open(argv[3]);
                if (!dataFile)
                    throw runtime_error(string("Cannot open memory file: ") + argv[3]);
            }
            readRecords(useStdin ? cin : dataFile, useStdin ? "memory" : argv[3], manual,
                        [&](const string &line, size_t)
                        {
                            istringstream record(line);
                            string addressText, valueText, extra;
                            int address, value;
                            if (!(record >> addressText >> valueText) || (record >> extra) ||
                                !decimalInRange(addressText, 0, MEM_WORDS - 1, address) ||
                                !decimalInRange(valueText, -32768, 65535, value))
                                return false;
                            simulator.loadData(static_cast<uint16_t>(address), static_cast<uint16_t>(value));
                            return true;
                        });
        }
        simulator.run();
        simulator.printTimingTable();
        simulator.printMetrics();
    }
    catch (const exception &error)
    {
        cerr << error.what() << '\n';
        return 1;
    }
}
