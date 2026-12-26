<script setup lang="ts">
import { ref } from "vue";
import CPU8080 from "../core/i8080";

const cpu = new CPU8080();
const version = ref(0);

function step() {
    cpu.step();
    version.value++;
}

function reset() {
    cpu.state.reset(true);
    version.value++;
}
</script>

<template>
    <div :data-v="version">
        <button @click="step">Step</button>
        <button @click="reset">Reset</button>
        <pre>PC={{ cpu.state.PC }} SP={{ cpu.state.SP }} A={{ cpu.state.registers.A }} HL={{ cpu.state.registers.HL }}</pre>
    </div>
</template>