#include "cpu_common.h"

/* ================= 辅助判断：指令编码的静态属性 ================= */

/* 该指令是否带有寄存器指示符字节（rA:rB） */
static int need_regid(int icode)
{
    switch (icode) {
    case I_RRMOVQ: case I_IRMOVQ: case I_RMMOVQ: case I_MRMOVQ:
    case I_ALU: case I_PUSHQ: case I_POPQ:
        return 1;
    default:
        return 0;
    }
}

/* 该指令是否带有 8 字节常数字段（立即数 / 目标地址） */
static int need_valC(int icode)
{
    switch (icode) {
    case I_IRMOVQ: case I_RMMOVQ: case I_MRMOVQ:
    case I_JMP: case I_CALL:
        return 1;
    default:
        return 0;
    }
}

/* 校验 icode:ifun 组合是否属于合法的 Y86-64 指令编码 */
static int instr_valid(int icode, int ifun)
{
    switch (icode) {
    case I_RRMOVQ: /* rrmovq/cmovXX：ifun 0..6 */
    case I_JMP:    /* jmp/jXX：ifun 0..6 */
        return ifun <= 6;
    case I_ALU:    /* addq/subq/andq/xorq：ifun 0..3 */
        return ifun <= 3;
    case I_HALT: case I_NOP: case I_IRMOVQ: case I_RMMOVQ:
    case I_MRMOVQ: case I_CALL: case I_RET: case I_PUSHQ: case I_POPQ:
        return ifun == 0;
    default:
        return 0;
    }
}

/* 校验寄存器字段编码：固定为 F 的位置必须是 F（15=RNONE） */
static int regid_valid(const CPU *cpu)
{
    switch (cpu->icode) {
    case I_IRMOVQ:             /* 无源寄存器：rA 恒为 F */
        return cpu->rA == RNONE;
    case I_PUSHQ: case I_POPQ: /* 栈操作只用 rA：rB 恒为 F */
        return cpu->rB == RNONE;
    default:
        return 1;
    }
}

/* ================= 阶段一：取指 =================
 * 按 PC 读指令字节并拆出 icode/ifun；依次做合法性检查（INS）、
 * halt 检查（HLT）；再按指令形态读寄存器字节与常数字段；
 * 最后由“1 + 寄存器字节 + 常数”拼出顺序地址 valP。
 * 每次 read_mem 之后都检查 stat：PC 越界会置 ADR，需立即返回。 */
void fetch(CPU *cpu)
{
    uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;
    cpu->icode = (int)(byte0 >> 4);
    cpu->ifun = (int)(byte0 & 15);

    if (!instr_valid(cpu->icode, cpu->ifun)) {
        cpu->stat = INS;
        return;
    }
    if (cpu->icode == I_HALT) {
        cpu->stat = HLT;
        return;
    }

    cpu->rA = RNONE;
    cpu->rB = RNONE;
    cpu->valC = 0;
    uint64_t next = cpu->pc + 1;

    if (need_regid(cpu->icode)) {
        uint64_t byte1 = read_mem(cpu, next, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = (int)(byte1 >> 4);
        cpu->rB = (int)(byte1 & 15);
        if (!regid_valid(cpu)) {
            cpu->stat = INS;
            return;
        }
        next += 1;
    }
    if (need_valC(cpu->icode)) {
        cpu->valC = read_mem(cpu, next, 8);
        if (cpu->stat != AOK) return;
        next += 8;
    }
    cpu->valP = next;
}

/* ================= 阶段二：译码 =================
 * 按指令类型选择源寄存器，把读出的值放到 valA/valB 两条“信号线”上：
 *   srcA：rrmovq/OPq/pushq 用 rA；popq/ret 隐式用 %rsp
 *   srcB：OPq/rmmovq 用 rB；pushq/popq/call/ret 隐式用 %rsp
 * RNONE 恒读出 0（reg[RNONE] 从不被写入）。 */
void decode(CPU *cpu)
{
    int srcA = RNONE, srcB = RNONE;

    switch (cpu->icode) {
    case I_RRMOVQ:
    case I_RMMOVQ:
    case I_ALU:
    case I_PUSHQ:
        srcA = cpu->rA;
        break;
    case I_POPQ:
    case I_RET:
        srcA = RSP;
        break;
    default:
        break;
    }

    switch (cpu->icode) {
    case I_ALU:
    case I_RMMOVQ:
    case I_MRMOVQ:
        srcB = cpu->rB;
        break;
    case I_PUSHQ:
    case I_POPQ:
    case I_CALL:
    case I_RET:
        srcB = RSP;
        break;
    default:
        break;
    }

    cpu->valA = cpu->reg[srcA];
    cpu->valB = cpu->reg[srcB];
}

/* ================= 阶段三：执行 =================
 * ALU 按指令类型计算 valE；OPq 同时更新条件码 ZF/SF/OF；
 * cmovXX 与 jXX 在这里根据条件码算出 cnd。
 * 全程使用 uint64_t 无符号运算，64 位回绕自然发生。 */
void execute(CPU *cpu)
{
    cpu->cnd = 0;

    switch (cpu->icode) {
    case I_ALU: {
        uint64_t a = cpu->valA, b = cpu->valB, e;
        switch (cpu->ifun) {
        case 0:  e = b + a; break;   /* addq */
        case 1:  e = b - a; break;   /* subq */
        case 2:  e = b & a; break;   /* andq */
        default: e = b ^ a; break;   /* xorq */
        }
        int64_t sa = (int64_t)a, sb = (int64_t)b, se = (int64_t)e;
        cpu->valE = e;
        cpu->zf = (e == 0);
        cpu->sf = (se < 0);
        if (cpu->ifun == 0)      /* 加法：同号相加，结果变号才溢出 */
            cpu->of = ((sa < 0) == (sb < 0)) && ((se < 0) != (sa < 0));
        else if (cpu->ifun == 1) /* 减法 b-a：异号相减，结果与 b 反号才溢出 */
            cpu->of = ((sa < 0) != (sb < 0)) && ((se < 0) != (sb < 0));
        else                     /* 逻辑运算不会算术溢出 */
            cpu->of = 0;
        break;
    }
    case I_RRMOVQ: /* 含 cmovXX：先算 valE 与 cnd，是否写回交给下一阶段 */
        cpu->valE = cpu->valA;
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    case I_IRMOVQ:
        cpu->valE = cpu->valC;
        break;
    case I_RMMOVQ: /* 有效地址 = 基址 + 位移 */
    case I_MRMOVQ:
        cpu->valE = cpu->valB + cpu->valC;
        break;
    case I_PUSHQ:  /* 栈指针下移一格（8 字节） */
    case I_CALL:
        cpu->valE = cpu->valB - 8;
        break;
    case I_POPQ:   /* 栈指针上移一格 */
    case I_RET:
        cpu->valE = cpu->valB + 8;
        break;
    case I_JMP:
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    default:
        break;
    }
}

/* ================= 阶段四：访存 =================
 * 写内存：rmmovq/pushq 写 valA，call 写返回地址 valP；
 * 读内存：mrmovq 用执行阶段算出的地址 valE，
 *         popq/ret 用译码阶段的旧栈顶地址 valA。
 * 越界由 read_mem/write_mem 置 ADR；注意出错后不要提前返回，
 * 让主循环继续调用写回（如 pushq 的 %rsp 递减仍要完成）。 */
void memory_stage(CPU *cpu)
{
    switch (cpu->icode) {
    case I_RMMOVQ:
    case I_PUSHQ:
        write_mem(cpu, cpu->valE, 8, cpu->valA);
        break;
    case I_CALL:
        write_mem(cpu, cpu->valE, 8, cpu->valP);
        break;
    case I_MRMOVQ:
        cpu->valM = read_mem(cpu, cpu->valE, 8);
        break;
    case I_POPQ:
    case I_RET:
        cpu->valM = read_mem(cpu, cpu->valA, 8);
        break;
    default:
        break;
    }
}

/* ================= 阶段五：写回 =================
 * 先选目的寄存器，再按“先 dstE(valE) 后 dstM(valM)”的顺序写入。
 * 顺序保证 popq %rsp 时内存读出的 valM 覆盖递增后的 valE。
 * cmovXX 条件不成立时 dstE 置 RNONE，即完全不写。 */
void write_back(CPU *cpu)
{
    int dstE = RNONE, dstM = RNONE;

    switch (cpu->icode) {
    case I_RRMOVQ:
        dstE = cpu->cnd ? cpu->rB : RNONE;
        break;
    case I_IRMOVQ:
    case I_ALU:
        dstE = cpu->rB;
        break;
    case I_PUSHQ:
    case I_POPQ:
    case I_CALL:
    case I_RET:
        dstE = RSP;
        break;
    default:
        break;
    }

    switch (cpu->icode) {
    case I_MRMOVQ:
    case I_POPQ:
        dstM = cpu->rA;
        break;
    default:
        break;
    }

    if (dstE != RNONE) cpu->reg[dstE] = cpu->valE;
    if (dstM != RNONE) cpu->reg[dstM] = cpu->valM;
}

/* ================= 阶段六：更新 PC =================
 * call 跳向目标地址；jXX 条件成立跳 valC 否则顺序执行；
 * ret 跳向从栈里弹出的返回地址 valM；其余顺序执行 valP。 */
void update_pc(CPU *cpu)
{
    switch (cpu->icode) {
    case I_CALL:
        cpu->pc = cpu->valC;
        break;
    case I_JMP:
        cpu->pc = cpu->cnd ? cpu->valC : cpu->valP;
        break;
    case I_RET:
        cpu->pc = cpu->valM;
        break;
    default:
        cpu->pc = cpu->valP;
        break;
    }
}





