import { CpuState } from "./cpu_state";

const Reg8 = {
    B: 0,
    C: 1,
    D: 2,
    E: 3,
    H: 4,
    L: 5,
    M: 6,
    A: 7,
} as const;
type Reg8 = (typeof Reg8)[keyof typeof Reg8];

const AluOp = {
    ADD: 0,
    ADC: 1,
    SUB: 2,
    SBB: 3,
    ANA: 4,
    XRA: 5,
    ORA: 6,
    CMP: 7,
} as const;
type AluOp = (typeof AluOp)[keyof typeof AluOp];

const Condition = {
    NZ: 0,
    Z: 1,
    NC: 2,
    C: 3,
    PO: 4,
    PE: 5,
    P: 6,
    M: 7,
} as const;
type Condition = (typeof Condition)[keyof typeof Condition];

export default class CPU8080 {
    private static readonly PARITY_TABLE: readonly boolean[] = Array.from(
        { length: 256 },
        (_, value) => {
            let bits = 0;
            for (let v = value; v !== 0; v &= v - 1) bits++;
            return (bits & 1) === 0;
        }
    );

    readonly state = new CpuState();

    private readonly registers = this.state.registers;
    private readonly flags = this.state.flags;

    step(): void {
        if (this.state.isHalted) return;
        const opcode = this.nextByte();
        this.execute(opcode);
    }

    execute(opcode: number): void {
        const op = opcode & 0xff;

        if (op >= 0x40 && op <= 0x7f && op !== 0x76) {
            const dst = ((op >> 3) & 0x07) as Reg8;
            const src = (op & 0x07) as Reg8;
            this.writeReg8(dst, this.readReg8(src));
            return;
        }

        // 0x80..0xBF: (ADD, ADC, SUB, SBB, ANA, XRA, ORA, CMP)
        if (op >= 0x80 && op <= 0xbf) {
            const aluOp = ((op >> 3) & 0x07) as AluOp;
            const src = (op & 0x07) as Reg8;
            this.executeAlu(aluOp, this.readReg8(src));
            return;
        }

        // 0x04..0x3E: INR r/M, DCR r/M, MVI r/M, d8
        if (op <= 0x3e) {
            const reg = ((op >> 3) & 0x07) as Reg8;
            switch (op & 0x07) {
                case 0x04: // INR r/M
                    this.writeReg8(reg, this.inc8(this.readReg8(reg)));
                    return;
                case 0x05: // DCR r/M
                    this.writeReg8(reg, this.dec8(this.readReg8(reg)));
                    return;
                case 0x06: // MVI r/M, d8
                    this.writeReg8(reg, this.nextByte());
                    return;
            }
        }

        // 0xC0..0xFF: RET/JMP/CALL
        if (op >= 0xc0) {
            const selector = ((op >> 3) & 0x07) as Condition;
            switch (op & 0x07) {
                case 0x00: // RET cc
                    this.retIf(this.checkCondition(selector));
                    return;
                case 0x02: // JMP cc, addr
                    this.jumpIf(this.checkCondition(selector));
                    return;
                case 0x04: // CALL cc, addr
                    this.callIf(this.checkCondition(selector));
                    return;
                case 0x06: // ADI, ACI, SUI, SBI, ANI, XRI, ORI, CPI
                    this.executeAlu(selector as AluOp, this.nextByte());
                    return;
                case 0x07: // RST 0..7
                    this.rst(op & 0x38);
                    return;
            }
        }

        switch (op) {
            // --- NOP ---
            case 0x00:
            case 0x08:
            case 0x10:
            case 0x18:
            case 0x20:
            case 0x28:
            case 0x30:
            case 0x38:
                break;

            // --- LXI ---
            case 0x01: this.registers.BC = this.nextWord(); break;
            case 0x11: this.registers.DE = this.nextWord(); break;
            case 0x21: this.registers.HL = this.nextWord(); break;
            case 0x31: this.state.SP = this.nextWord(); break;

            // --- INX / DCX ---
            case 0x03: this.registers.BC = (this.registers.BC + 1) & 0xffff; break;
            case 0x13: this.registers.DE = (this.registers.DE + 1) & 0xffff; break;
            case 0x23: this.registers.HL = (this.registers.HL + 1) & 0xffff; break;
            case 0x33: this.state.SP = (this.state.SP + 1) & 0xffff; break;

            case 0x0b: this.registers.BC = (this.registers.BC - 1) & 0xffff; break;
            case 0x1b: this.registers.DE = (this.registers.DE - 1) & 0xffff; break;
            case 0x2b: this.registers.HL = (this.registers.HL - 1) & 0xffff; break;
            case 0x3b: this.state.SP = (this.state.SP - 1) & 0xffff; break;

            // --- DAD ---
            case 0x09: this.dad(this.registers.BC); break;
            case 0x19: this.dad(this.registers.DE); break;
            case 0x29: this.dad(this.registers.HL); break;
            case 0x39: this.dad(this.state.SP); break;

            // --- Write / Read Memory ---
            case 0x02: this.writeByteAt(this.registers.BC, this.registers.A); break; // STAX B
            case 0x12: this.writeByteAt(this.registers.DE, this.registers.A); break; // STAX D
            case 0x0a: this.registers.A = this.readByteAt(this.registers.BC); break; // LDAX B
            case 0x1a: this.registers.A = this.readByteAt(this.registers.DE); break; // LDAX D
            case 0x22: this.writeWordAt(this.nextWord(), this.registers.HL); break;  // SHLD addr
            case 0x2a: this.registers.HL = this.readWordAt(this.nextWord()); break;  // LHLD addr
            case 0x32: this.writeByteAt(this.nextWord(), this.registers.A); break;   // STA addr
            case 0x3a: this.registers.A = this.readByteAt(this.nextWord()); break;   // LDA addr

            // --- Special ---
            case 0x07: { // RLC
                const highBit = (this.registers.A >> 7) & 1;
                this.registers.A = ((this.registers.A << 1) | highBit) & 0xff;
                this.flags.CY = highBit !== 0;
                break;
            }
            case 0x0f: { // RRC
                const lowBit = this.registers.A & 1;
                this.registers.A = ((this.registers.A >> 1) | (lowBit << 7)) & 0xff;
                this.flags.CY = lowBit !== 0;
                break;
            }
            case 0x17: { // RAL
                const highBit = (this.registers.A >> 7) & 1;
                const carryIn = this.flags.CY ? 1 : 0;
                this.registers.A = ((this.registers.A << 1) | carryIn) & 0xff;
                this.flags.CY = highBit !== 0;
                break;
            }
            case 0x1f: { // RAR
                const lowBit = this.registers.A & 1;
                const carryIn = this.flags.CY ? 0x80 : 0;
                this.registers.A = ((this.registers.A >> 1) | carryIn) & 0xff;
                this.flags.CY = lowBit !== 0;
                break;
            }
            case 0x27: this.daa(); break;                                 // DAA
            case 0x2f: this.registers.A ^= 0xff; break;                   // CMA
            case 0x37: this.flags.CY = true; break;                       // STC
            case 0x3f: this.flags.CY = !this.flags.CY; break;             // CMC

            // --- HLT ---
            case 0x76: this.state.isHalted = true; break;                 // HLT

            // --- POP / PUSH ---
            case 0xc1: this.registers.BC = this.pop(); break;             // POP B
            case 0xd1: this.registers.DE = this.pop(); break;             // POP D
            case 0xe1: this.registers.HL = this.pop(); break;             // POP H
            case 0xf1: this.state.PSW = this.pop(); break;                // POP PSW

            case 0xc5: this.push(this.registers.BC); break;               // PUSH B
            case 0xd5: this.push(this.registers.DE); break;               // PUSH D
            case 0xe5: this.push(this.registers.HL); break;               // PUSH H
            case 0xf5: this.push(this.state.PSW); break;                  // PUSH PSW

            // --- Condition ---
            case 0xc3:
            case 0xcb: // JMP addr
                this.state.PC = this.nextWord();
                break;

            case 0xc9:
            case 0xd9: // RET
                this.state.PC = this.pop();
                break;

            case 0xcd:
            case 0xdd:
            case 0xed:
            case 0xfd: // CALL addr
                this.callIf(true);
                break;

            // --- Change Regs ---
            case 0xe3: { // XTHL
                const top = this.readWordAt(this.state.SP);
                this.writeWordAt(this.state.SP, this.registers.HL);
                this.registers.HL = top;
                break;
            }
            case 0xe9: // PCHL
                this.state.PC = this.registers.HL;
                break;
            case 0xeb: // XCHG
                [this.registers.DE, this.registers.HL] = [this.registers.HL, this.registers.DE];
                break;
            case 0xf9: // SPHL
                this.state.SP = this.registers.HL;
                break;

            // --- PORTS / INT ---
            case 0xd3: this.state.appendPort(this.nextByte(), this.registers.A); break; // OUT port
            case 0xdb: this.registers.A = this.state.readPort(this.nextByte()); break;  // IN port
            case 0xf3: this.state.canInterrupt = false; break;                          // DI
            case 0xfb: this.state.canInterrupt = true; break;                           // EI
        }
    }

    // ==================== MEMORY ====================

    private readByteAt(address: number): number {
        return this.state.memory[address & 0xffff];
    }

    private writeByteAt(address: number, value: number): void {
        this.state.memory[address & 0xffff] = value & 0xff;
    }

    private readWordAt(address: number): number {
        const low = this.readByteAt(address);
        const high = this.readByteAt(address + 1);
        return (high << 8) | low;
    }

    private writeWordAt(address: number, value: number): void {
        this.writeByteAt(address, value & 0xff);
        this.writeByteAt(address + 1, (value >>> 8) & 0xff);
    }

    private nextByte(): number {
        const byte = this.readByteAt(this.state.PC);
        this.state.PC = (this.state.PC + 1) & 0xffff;
        return byte;
    }

    private nextWord(): number {
        const low = this.nextByte();
        const high = this.nextByte();
        return (high << 8) | low;
    }

    private push(value: number): void {
        this.state.SP = (this.state.SP - 2) & 0xffff;
        this.writeWordAt(this.state.SP, value);
    }

    private pop(): number {
        const word = this.readWordAt(this.state.SP);
        this.state.SP = (this.state.SP + 2) & 0xffff;
        return word;
    }

    // ==================== read / write regs ====================

    private readReg8(reg: Reg8): number {
        switch (reg) {
            case Reg8.B: return this.registers.B;
            case Reg8.C: return this.registers.C;
            case Reg8.D: return this.registers.D;
            case Reg8.E: return this.registers.E;
            case Reg8.H: return this.registers.H;
            case Reg8.L: return this.registers.L;
            case Reg8.M: return this.readByteAt(this.registers.HL);
            case Reg8.A: return this.registers.A;
        }
    }

    private writeReg8(reg: Reg8, value: number): void {
        const byte = value & 0xff;
        switch (reg) {
            case Reg8.B: this.registers.B = byte; break;
            case Reg8.C: this.registers.C = byte; break;
            case Reg8.D: this.registers.D = byte; break;
            case Reg8.E: this.registers.E = byte; break;
            case Reg8.H: this.registers.H = byte; break;
            case Reg8.L: this.registers.L = byte; break;
            case Reg8.M: this.writeByteAt(this.registers.HL, byte); break;
            case Reg8.A: this.registers.A = byte; break;
        }
    }

    private checkCondition(condition: Condition): boolean {
        switch (condition) {
            case Condition.NZ: return !this.flags.Z;
            case Condition.Z:  return this.flags.Z;
            case Condition.NC: return !this.flags.CY;
            case Condition.C:  return this.flags.CY;
            case Condition.PO: return !this.flags.P;
            case Condition.PE: return this.flags.P;
            case Condition.P:  return !this.flags.S;
            case Condition.M:  return this.flags.S;
        }
    }

    // ==================== Flags / ALU ====================

    private setSZP(value: number): void {
        const byte = value & 0xff;
        this.flags.Z = byte === 0;
        this.flags.S = (byte & 0x80) !== 0;
        this.flags.P = CPU8080.PARITY_TABLE[byte];
    }

    private executeAlu(op: AluOp, value: number): void {
        const carry = this.flags.CY ? 1 : 0;
        switch (op) {
            case AluOp.ADD:
                this.registers.A = this.addWithCarry(this.registers.A, value, 0);
                break;
            case AluOp.ADC:
                this.registers.A = this.addWithCarry(this.registers.A, value, carry);
                break;
            case AluOp.SUB:
                this.registers.A = this.subWithBorrow(this.registers.A, value, 0);
                break;
            case AluOp.SBB:
                this.registers.A = this.subWithBorrow(this.registers.A, value, carry);
                break;
            case AluOp.ANA:
                this.andA(value);
                break;
            case AluOp.XRA:
                this.xorA(value);
                break;
            case AluOp.ORA:
                this.orA(value);
                break;
            case AluOp.CMP:
                this.subWithBorrow(this.registers.A, value, 0);
                break;
        }
    }

    private addWithCarry(a: number, b: number, carry: number): number {
        const sum = a + b + carry;
        const result = sum & 0xff;
        this.flags.CY = sum > 0xff;
        this.flags.AC = (a & 0x0f) + (b & 0x0f) + carry > 0x0f;
        this.setSZP(result);
        return result;
    }

    private subWithBorrow(a: number, b: number, borrow: number): number {
        const diff = a - b - borrow;
        const result = diff & 0xff;
        this.flags.CY = diff < 0;
        this.flags.AC = (a & 0x0f) - (b & 0x0f) - borrow >= 0;
        this.setSZP(result);
        return result;
    }

    private inc8(value: number): number {
        const result = (value + 1) & 0xff;
        this.flags.AC = (result & 0x0f) === 0;
        this.setSZP(result);
        return result;
    }

    private dec8(value: number): number {
        const result = (value - 1) & 0xff;
        this.flags.AC = (value & 0x0f) !== 0;
        this.setSZP(result);
        return result;
    }

    private dad(value: number): void {
        const sum = this.registers.HL + value;
        this.flags.CY = sum > 0xffff;
        this.registers.HL = sum & 0xffff;
    }

    private andA(value: number): void {
        const a = this.registers.A;
        const result = (a & value) & 0xff;
        this.flags.CY = false;
        this.flags.AC = ((a | value) & 0x08) !== 0;
        this.registers.A = result;
        this.setSZP(result);
    }

    private xorA(value: number): void {
        const result = (this.registers.A ^ value) & 0xff;
        this.flags.CY = false;
        this.flags.AC = false;
        this.registers.A = result;
        this.setSZP(result);
    }

    private orA(value: number): void {
        const result = (this.registers.A | value) & 0xff;
        this.flags.CY = false;
        this.flags.AC = false;
        this.registers.A = result;
        this.setSZP(result);
    }

    private daa(): void {
        const low = this.registers.A & 0x0f;
        const high = this.registers.A >> 4;
        let correction = 0;
        let carry = this.flags.CY;

        if (low > 9 || this.flags.AC) {
            correction += 0x06;
        }
        if (high > 9 || this.flags.CY || (high >= 9 && low > 9)) {
            correction += 0x60;
            carry = true;
        }

        this.registers.A = this.addWithCarry(this.registers.A, correction, 0);
        this.flags.CY = carry;
    }

    // ==================== Condition jmp / call ====================

    private jumpIf(condition: boolean): void {
        const address = this.nextWord();
        if (condition) {
            this.state.PC = address;
        }
    }

    private callIf(condition: boolean): void {
        const address = this.nextWord();
        if (condition) {
            this.push(this.state.PC);
            this.state.PC = address;
        }
    }

    private retIf(condition: boolean): void {
        if (condition) {
            this.state.PC = this.pop();
        }
    }

    private rst(vector: number): void {
        this.push(this.state.PC);
        this.state.PC = vector;
    }
}