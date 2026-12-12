package org.firstinspires.ftc.teamcode.testing;

import org.objectweb.asm.ClassReader;
import org.objectweb.asm.ClassVisitor;
import org.objectweb.asm.ClassWriter;
import org.objectweb.asm.MethodVisitor;
import org.objectweb.asm.Opcodes;

import java.lang.instrument.ClassFileTransformer;
import java.lang.instrument.Instrumentation;
import java.security.ProtectionDomain;

/** Installs the test-only clock in the classes whose production code reads the wall clock. */
public final class TestClockAgent {
    private static final String CLOCK = "org/firstinspires/ftc/teamcode/TestClock";
    private static final String TEAM = "org/firstinspires/ftc/teamcode/";

    private TestClockAgent() {
    }

    public static void premain(String arguments, Instrumentation instrumentation) {
        instrumentation.addTransformer(new ClassFileTransformer() {
            @Override
            public byte[] transform(ClassLoader loader, String name, Class<?> type,
                                    ProtectionDomain domain, byte[] bytes) {
                if (name == null || !needsClock(name)) {
                    return null;
                }
                ClassReader reader = new ClassReader(bytes);
                ClassWriter writer = new ClassWriter(reader, 0);
                reader.accept(new ClassVisitor(Opcodes.ASM9, writer) {
                    @Override
                    public MethodVisitor visitMethod(int access, String method, String descriptor,
                                                     String signature, String[] exceptions) {
                        return new MethodVisitor(Opcodes.ASM9,
                                super.visitMethod(access, method, descriptor, signature, exceptions)) {
                            @Override
                            public void visitMethodInsn(int opcode, String owner, String methodName,
                                                        String methodDescriptor, boolean isInterface) {
                                if (opcode == Opcodes.INVOKESTATIC && owner.equals("java/lang/System")
                                        && (methodName.equals("nanoTime")
                                        || methodName.equals("currentTimeMillis"))) {
                                    owner = CLOCK;
                                } else if (opcode == Opcodes.INVOKESTATIC
                                        && owner.equals("java/lang/Thread") && methodName.equals("sleep")
                                        && methodDescriptor.equals("(J)V")) {
                                    owner = CLOCK;
                                }
                                super.visitMethodInsn(opcode, owner, methodName, methodDescriptor,
                                        isInterface);
                            }
                        };
                    }
                }, 0);
                return writer.toByteArray();
            }
        });
    }

    private static boolean needsClock(String name) {
        if (name.startsWith("com/pedropathing/")
                || name.equals("com/qualcomm/robotcore/util/ElapsedTime")
                || name.equals("com/qualcomm/robotcore/eventloop/opmode/LinearOpMode")) {
            return true;
        }
        if (!name.startsWith(TEAM)) {
            return false;
        }
        String relative = name.substring(TEAM.length());
        if (relative.endsWith("Test")) {
            return false;
        }
        return relative.startsWith("CellAimer")
                || relative.startsWith("iamyou")
                || relative.startsWith("SweepAndShootAuto")
                || relative.startsWith("shootCommand")
                || relative.startsWith("TractionMecanumBase")
                || relative.startsWith("pedroPathing/AllianceAuto")
                || relative.startsWith("pedroPathing/TipAwareAuto");
    }
}
