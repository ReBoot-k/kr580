export interface DisassembledInstruction {
    address: number;
    bytes: number[];
    mnemonic: string;
    size: number;
}

const REGISTERS = ['B', 'C', 'D', 'E', 'H', 'L', 'M', 'A'] as const;
const RP = ['B', 'D', 'H', 'SP'] as const;
const RP_PUSH = ['B', 'D', 'H', 'PSW'] as const;
const CC = ['NZ', 'Z', 'NC', 'C', 'PO', 'PE', 'P', 'M'] as const;
const ALU_OPS = ['ADD', 'ADC', 'SUB', 'SBB', 'ANA', 'XRA', 'ORA', 'CMP'] as const;
const ALU_IMM = ['ADI', 'ACI', 'SUI', 'SBI', 'ANI', 'XRI', 'ORI', 'CPI'] as const;

const hex8 = (v: number): string => v.toString(16).toUpperCase().padStart(2, '0');
const hex16 = (v: number): string => v.toString(16).toUpperCase().padStart(4, '0');

export function disassembleOne(memory: Uint8Array, address: number): DisassembledInstruction {
    const opcode = memory[address] ?? 0;
    const byte1 = memory[address + 1] ?? 0;
    const byte2 = memory[address + 2] ?? 0;
    const imm16 = (byte2 << 8) | byte1;

    let mnemonic = '';
    let size = 1;

    if ([0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38].includes(opcode)) {
        mnemonic = opcode === 0x00 ? 'NOP' : `*NOP`;
    } else if (opcode === 0x76) {
        mnemonic = 'HLT';
    } else if ((opcode & 0xc0) === 0x40) {
        const dst = REGISTERS[(opcode >> 3) & 7];
        const src = REGISTERS[opcode & 7];
        mnemonic = `MOV ${dst}, ${src}`;
    } else if ((opcode & 0xc0) === 0x80) {
        const op = ALU_OPS[(opcode >> 3) & 7];
        const src = REGISTERS[opcode & 7];
        mnemonic = `${op} ${src}`;
    } else if ((opcode & 0xc7) === 0x06) {
        const dst = REGISTERS[(opcode >> 3) & 7];
        mnemonic = `MVI ${dst}, 0x${hex8(byte1)}`;
        size = 2;
    } else if ((opcode & 0xc7) === 0xc6) {
        const op = ALU_IMM[(opcode >> 3) & 7];
        mnemonic = `${op} 0x${hex8(byte1)}`;
        size = 2;
    } else if ((opcode & 0xcf) === 0x01) {
        mnemonic = `LXI ${RP[(opcode >> 4) & 3]}, 0x${hex16(imm16)}`;
        size = 3;
    } else if ((opcode & 0xcf) === 0x03) {
        mnemonic = `INX ${RP[(opcode >> 4) & 3]}`;
    } else if ((opcode & 0xcf) === 0x0b) {
        mnemonic = `DCX ${RP[(opcode >> 4) & 3]}`;
    } else if ((opcode & 0xcf) === 0x09) {
        mnemonic = `DAD ${RP[(opcode >> 4) & 3]}`;
    } else if ((opcode & 0xc7) === 0x04) {
        mnemonic = `INR ${REGISTERS[(opcode >> 3) & 7]}`;
    } else if ((opcode & 0xc7) === 0x05) {
        mnemonic = `DCR ${REGISTERS[(opcode >> 3) & 7]}`;
    } else if ((opcode & 0xcf) === 0xc5) {
        mnemonic = `PUSH ${RP_PUSH[(opcode >> 4) & 3]}`;
    } else if ((opcode & 0xcf) === 0xc1) {
        mnemonic = `POP ${RP_PUSH[(opcode >> 4) & 3]}`;
    } else if ((opcode & 0xc7) === 0xc0) {
        mnemonic = `R${CC[(opcode >> 3) & 7]}`;
    } else if ((opcode & 0xc7) === 0xc2) {
        mnemonic = `J${CC[(opcode >> 3) & 7]} 0x${hex16(imm16)}`;
        size = 3;
    } else if ((opcode & 0xc7) === 0xc4) {
        mnemonic = `C${CC[(opcode >> 3) & 7]} 0x${hex16(imm16)}`;
        size = 3;
    } else if ((opcode & 0xc7) === 0xc7) {
        mnemonic = `RST ${(opcode >> 3) & 7}`;
    } else {
        switch (opcode) {
            case 0x02: mnemonic = 'STAX B'; break;
            case 0x12: mnemonic = 'STAX D'; break;
            case 0x0a: mnemonic = 'LDAX B'; break;
            case 0x1a: mnemonic = 'LDAX D'; break;
            case 0x22: mnemonic = `SHLD 0x${hex16(imm16)}`; size = 3; break;
            case 0x2a: mnemonic = `LHLD 0x${hex16(imm16)}`; size = 3; break;
            case 0x32: mnemonic = `STA 0x${hex16(imm16)}`; size = 3; break;
            case 0x3a: mnemonic = `LDA 0x${hex16(imm16)}`; size = 3; break;
            case 0x07: mnemonic = 'RLC'; break;
            case 0x0f: mnemonic = 'RRC'; break;
            case 0x17: mnemonic = 'RAL'; break;
            case 0x1f: mnemonic = 'RAR'; break;
            case 0x27: mnemonic = 'DAA'; break;
            case 0x2f: mnemonic = 'CMA'; break;
            case 0x37: mnemonic = 'STC'; break;
            case 0x3f: mnemonic = 'CMC'; break;
            case 0xc3: mnemonic = `JMP 0x${hex16(imm16)}`; size = 3; break;
            case 0xcb: mnemonic = `*JMP 0x${hex16(imm16)}`; size = 3; break;
            case 0xc9: mnemonic = 'RET'; break;
            case 0xd9: mnemonic = '*RET'; break;
            case 0xcd: mnemonic = `CALL 0x${hex16(imm16)}`; size = 3; break;
            case 0xdd:
            case 0xed:
            case 0xfd: mnemonic = `*CALL 0x${hex16(imm16)}`; size = 3; break;
            case 0xd3: mnemonic = `OUT 0x${hex8(byte1)}`; size = 2; break;
            case 0xdb: mnemonic = `IN 0x${hex8(byte1)}`; size = 2; break;
            case 0xe3: mnemonic = 'XTHL'; break;
            case 0xe9: mnemonic = 'PCHL'; break;
            case 0xeb: mnemonic = 'XCHG'; break;
            case 0xf3: mnemonic = 'DI'; break;
            case 0xf9: mnemonic = 'SPHL'; break;
            case 0xfb: mnemonic = 'EI'; break;
            default: mnemonic = `DB 0x${hex8(opcode)}`; break;
        }
    }

    return {
        address,
        bytes: Array.from(memory.subarray(address, address + size)),
        mnemonic,
        size,
    };
}

export function disassemble(
    memory: Uint8Array,
    startAddress = 0,
    endAddress = memory.length
): DisassembledInstruction[] {
    const result: DisassembledInstruction[] = [];
    let pc = startAddress;
    const limit = Math.min(endAddress, memory.length);

    while (pc < limit) {
        const instr = disassembleOne(memory, pc);
        result.push(instr);
        pc += instr.size;
    }

    return result;
}

export function formatInstruction(instr: DisassembledInstruction): string {
    const addr = hex16(instr.address);
    const bytes = instr.bytes.map(hex8).join(' ').padEnd(8, ' ');
    return `${addr}: ${bytes}  ${instr.mnemonic}`;
}