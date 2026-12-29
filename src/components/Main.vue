<script setup lang="ts">
import { ref } from "vue";
import CPU8080 from "../core/i8080";
import { disassemble } from "../core/disasm";

const cpu = new CPU8080();
const registers = cpu.state.registers;
const flags = cpu.state.flags;
const version = ref(0);

cpu.state.loadProgram([0x3C, 0xC2, 0x00, 0x00, 0x76]);

function step() {
    cpu.step();
    version.value++;
}

function reset() {
    cpu.state.reset(true);
    version.value++;
}

async function run() {
    for (let i = cpu.state.PC; i <= 0xFFFF; i++) {
        if (cpu.state.isHalted === true) break;
        cpu.step();
        version.value++;    
        await new Promise((resolve) => setTimeout(resolve, 10));
    }
}

function getPartMemory(targetIndex: number, base = 0, offset = 64) {
    const htmlHex = Array.from(cpu.state.memory.slice(base, offset), (b, i) => {
        const hex = (b & 0xff).toString(16).padStart(2, "0").toUpperCase();
        return i === targetIndex ? `<b>${hex}</b>` : hex;
    }).join(" ");

    return htmlHex;
}
</script>

<template>
    <div :data-v="version">
        <button @click="run">Run</button>
        <button @click="step">Step</button>
        <button @click="reset">Reset</button>
        <pre v-html="getPartMemory(cpu.state.PC, 0, 64)"></pre>
        <pre>{{ disassemble(cpu.state.memory, 0, 6).map(item => item.mnemonic).join("\n") }}</pre>
        <pre>PC={{ cpu.state.PC }} SP={{ cpu.state.SP }}</pre>
        <pre>A={{ registers.A }}</pre>
        <pre>B={{ registers.B }} {{ '\t' }} C={{ registers.C }} </pre>
        <pre>D={{ registers.D }} {{ '\t' }} E={{ registers.E }}</pre>
        <pre>H={{ registers.H }} {{ '\t' }} L={{ registers.L }}</pre>
        <pre>Flags:<br></pre>
        <pre>Z S P C AC</pre>
        <pre>{{ flags.Z === true ? 1 : 0 }} {{ flags.S === true ? 1 : 0 }} {{ flags.P === true ? 1 : 0 }} {{ flags.CY === true ? 1 : 0 }} {{ flags.AC === true ? 1 : 0 }}</pre>

    </div>
</template>