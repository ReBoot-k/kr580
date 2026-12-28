import { Registers } from "./registers";

const FLAG_CY = 0x01;
const FLAG_FIXED_1 = 0x02;
const FLAG_P = 0x04;
const FLAG_AC = 0x10;
const FLAG_Z = 0x40;
const FLAG_S = 0x80;

const MEMORY_SIZE = 65536; 
const PORT_COUNT = 256;

export interface CpuFlags {
    CY: boolean;
    P: boolean;
    AC: boolean;
    Z: boolean;
    S: boolean;
}

export class CpuState {
    readonly registers = new Registers();
    readonly memory = new Uint8Array(MEMORY_SIZE).fill(0);
    readonly flags: CpuFlags = {
        CY: false,
        P: false,
        AC: false,
        Z: false,
        S: false,
    };

    canInterrupt = false;
    isHalted = false;

    private _PC = 0;
    private _SP = 0;

    private portIn: number[][] = Array.from({ length: PORT_COUNT }, () => []);
    private portOut: number[][] = Array.from({ length: PORT_COUNT }, () => []);

    get PC(): number { return this._PC; }
    set PC(value: number) { this._PC = value & 0xffff; }

    get SP(): number { return this._SP; }
    set SP(value: number) { this._SP = value & 0xffff; }

    get F(): number {
        return (
            (this.flags.CY ? FLAG_CY : 0) |
            FLAG_FIXED_1 |
            (this.flags.P ? FLAG_P : 0) |
            (this.flags.AC ? FLAG_AC : 0) |
            (this.flags.Z ? FLAG_Z : 0) |
            (this.flags.S ? FLAG_S : 0)
        );
    }

    set F(value: number) {
        this.flags.CY = (value & FLAG_CY) !== 0;
        this.flags.P = (value & FLAG_P) !== 0;
        this.flags.AC = (value & FLAG_AC) !== 0;
        this.flags.Z = (value & FLAG_Z) !== 0;
        this.flags.S = (value & FLAG_S) !== 0;
    }

    get PSW(): number {
        return (this.registers.A << 8) | this.F;
    }

    set PSW(value: number) {
        this.registers.A = (value >>> 8) & 0xff;
        this.F = value & 0xff;
    }

    loadProgram(bytes: ArrayLike<number>, startAddress = 0): void {
        const base = startAddress & 0xffff;
        for (let i = 0; i < bytes.length; i++) {
            this.memory[(base + i) & 0xffff] = bytes[i] & 0xff;
        }
    }

    reset(clearMemory = false): void {
        this.registers.reset();
        this._PC = 0;
        this._SP = 0;
        this.canInterrupt = false;
        this.isHalted = false;
        this.F = 0;

        for (let i = 0; i < PORT_COUNT; i++) {
            this.portIn[i].length = 0;
            this.portOut[i].length = 0;
        }

        if (clearMemory) {
            this.memory.fill(0);
        }
    }

    appendPort(port: number, value: number): void {
        this.portOut[port & 0xff].push(value & 0xff);
    }

    readPort(port: number): number {
        return this.portIn[port & 0xff].shift() ?? 0;
    }

    pushPortInput(port: number, value: number): void {
        this.portIn[port & 0xff].push(value & 0xff);
    }

    shiftPortOutput(port: number): number | undefined {
        return this.portOut[port & 0xff].shift();
    }
}