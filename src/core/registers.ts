export class Registers {
    private _A = 0;
    private _B = 0;
    private _C = 0;
    private _D = 0;
    private _E = 0;
    private _H = 0;
    private _L = 0;

    get A(): number { return this._A; }
    set A(value: number) { this._A = value & 0xff; }

    get B(): number { return this._B; }
    set B(value: number) { this._B = value & 0xff; }

    get C(): number { return this._C; }
    set C(value: number) { this._C = value & 0xff; }

    get BC(): number { return (this._B << 8) | this._C; }
    set BC(value: number) {
        this._B = (value >>> 8) & 0xff;
        this._C = value & 0xff;
    }

    get D(): number { return this._D; }
    set D(value: number) { this._D = value & 0xff; }

    get E(): number { return this._E; }
    set E(value: number) { this._E = value & 0xff; }

    get DE(): number { return (this._D << 8) | this._E; }
    set DE(value: number) {
        this._D = (value >>> 8) & 0xff;
        this._E = value & 0xff;
    }

    get H(): number { return this._H; }
    set H(value: number) { this._H = value & 0xff; }

    get L(): number { return this._L; }
    set L(value: number) { this._L = value & 0xff; }

    get HL(): number { return (this._H << 8) | this._L; }
    set HL(value: number) {
        this._H = (value >>> 8) & 0xff;
        this._L = value & 0xff;
    }

    reset(): void {
        this._A = 0;
        this._B = 0;
        this._C = 0;
        this._D = 0;
        this._E = 0;
        this._H = 0;
        this._L = 0;
    }
}