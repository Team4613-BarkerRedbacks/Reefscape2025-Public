package arachne4.lib.logging;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import javax.annotation.processing.AbstractProcessor;
import javax.annotation.processing.Processor;
import javax.annotation.processing.RoundEnvironment;
import javax.annotation.processing.SupportedAnnotationTypes;
import javax.lang.model.SourceVersion;
import javax.lang.model.element.Element;
import javax.lang.model.element.ElementKind;
import javax.lang.model.element.Modifier;
import javax.lang.model.element.PackageElement;
import javax.lang.model.element.RecordComponentElement;
import javax.lang.model.element.TypeElement;
import javax.lang.model.type.TypeMirror;
import javax.tools.Diagnostic;
import com.google.auto.service.AutoService;
import com.palantir.javapoet.ArrayTypeName;
import com.palantir.javapoet.ClassName;
import com.palantir.javapoet.JavaFile;
import com.palantir.javapoet.MethodSpec;
import com.palantir.javapoet.ParameterizedTypeName;
import com.palantir.javapoet.TypeName;
import com.palantir.javapoet.TypeSpec;
import com.palantir.javapoet.WildcardTypeName;
import edu.wpi.first.util.struct.Struct;
import edu.wpi.first.util.struct.StructSerializable;

/**
 * Automatically generates structs for serialization of records annotated with {@link AutoStruct}.
 */
@SupportedAnnotationTypes("arachne4.lib.logging.AutoStruct")
@AutoService(Processor.class)
public class AutoStructAnnotationProcessor extends AbstractProcessor {
    private static String getPackageName(Element e) {
        if (e == null) return null;

        if (!e.getKind().equals(ElementKind.PACKAGE)) {
            return getPackageName(e.getEnclosingElement());
        }

        return ((PackageElement) e).getQualifiedName().toString();
    }

    @Override
    public boolean process(Set<? extends TypeElement> annotations, RoundEnvironment roundEnv) {
        Optional<? extends TypeElement> annotationOptional = annotations.stream()
            .filter(te -> te.getQualifiedName().toString().equals(AutoStruct.class.getCanonicalName()))
            .findFirst();

        if (!annotationOptional.isPresent()) {
            return false;
        }

        TypeElement annotation = annotationOptional.get();
        for (Element classElement : roundEnv.getElementsAnnotatedWith(annotation)) {
            if (!classElement.getKind().equals(ElementKind.RECORD)) {
                processingEnv.getMessager()
                    .printMessage(
                        Diagnostic.Kind.ERROR,
                        String.format(
                            "@AutoStruct annotation should only be applied to record types, but was applied to %s, which is a %s.",
                            classElement.asType(),
                            classElement.getKind()));
                continue; // struct class cannot be generated, skip to next annotated class
            }

            TypeMirror structSerializableType = processingEnv.getElementUtils()
                .getTypeElement(StructSerializable.class.getCanonicalName())
                .asType();

            List<RecordComponentElement> fields = classElement.getEnclosedElements()
                .stream()
                .filter(e -> e.getKind().equals(ElementKind.RECORD_COMPONENT))
                .map(RecordComponentElement.class::cast)
                .toList();

            List<String> unserializableFields = fields.stream()
                .filter(
                    e -> !e.asType().getKind().isPrimitive()
                        && !processingEnv.getTypeUtils().isAssignable(e.asType(), structSerializableType))
                .map(field -> field.asType() + " " + field.getSimpleName())
                .toList();

            if (!unserializableFields.isEmpty()) {
                processingEnv.getMessager()
                    .printMessage(
                        Diagnostic.Kind.ERROR,
                        String.format(
                            "%s is annotated with @AutoStruct, but contains unserializable fields: %s",
                            classElement.asType(),
                            unserializableFields));
                continue; // struct class cannot be generated, skip to next annotated class
            }

            if (!processingEnv.getTypeUtils().isAssignable(classElement.asType(), structSerializableType)) {
                processingEnv.getMessager()
                    .printMessage(
                        Diagnostic.Kind.ERROR,
                        String.format(
                            "%s is annotated with @AutoStruct, but does not implement StructSerializable",
                            classElement.asType()));
                // continue to attempt to generate struct class
            }

            if (classElement.getEnclosedElements()
                .stream()
                .noneMatch(
                    e -> e.getKind().isField()
                        && e.getSimpleName().contentEquals("struct")
                        && e.getModifiers().containsAll(Set.of(Modifier.PUBLIC, Modifier.STATIC, Modifier.FINAL)))) {
                processingEnv.getMessager()
                    .printMessage(
                        Diagnostic.Kind.ERROR,
                        String.format(
                            "%s is annotated with @AutoStruct, but does not declare a public static final field `struct`",
                            classElement.asType()));
                // continue to attempt to generate struct class
            }

            TypeName annotatedClass = TypeName.get(classElement.asType());
            String structClassName = classElement.getSimpleName() + "AutoStruct";
            String packageName = getPackageName(classElement);

            JavaFile file = JavaFile.builder(
                packageName,
                TypeSpec
                    .classBuilder(structClassName)
                    .addModifiers(Modifier.PUBLIC)
                    .addSuperinterface(ParameterizedTypeName.get(ClassName.get(Struct.class), annotatedClass))
                    .addMethod(spec_getTypeClass(annotatedClass))
                    .addMethod(spec_getTypeString(annotatedClass))
                    .addMethod(spec_getSize(fields))
                    .addMethod(spec_getSchema(fields))
                    .addMethod(spec_getNested(fields))
                    .addMethod(spec_unpack(annotatedClass, fields))
                    .addMethod(spec_pack(annotatedClass, fields))
                    .build())
                .build();

            try {
                file.writeTo(processingEnv.getFiler());
            }
            catch (IOException e) {
                processingEnv.getMessager().printMessage(Diagnostic.Kind.ERROR, "Failed to write class", classElement);
                e.printStackTrace();
            }
        }

        return true;
    }

    @Override
    public SourceVersion getSupportedSourceVersion() {
        return SourceVersion.latestSupported();
    }

    private MethodSpec spec_getTypeClass(TypeName annotatedClass) {
        return MethodSpec.methodBuilder("getTypeClass")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .returns(
                ParameterizedTypeName.get(
                    ClassName.get(Class.class),
                    annotatedClass))
            .addCode("return $L.class;\n", annotatedClass.toString())
            .build();
    }

    private MethodSpec spec_getTypeString(TypeName annotatedClass) {
        return MethodSpec.methodBuilder("getTypeString")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .returns(String.class)
            .addCode("return \"struct:$L\";\n", guessSimpleTypeName(annotatedClass))
            .build();
    }

    private MethodSpec spec_getSize(List<RecordComponentElement> fields) {
        return MethodSpec.methodBuilder("getSize")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .returns(TypeName.INT)
            .addCode(
                "return $L;\n",
                String.join(
                    " + ",
                    fields.stream()
                        .map(field -> {
                            TypeName fieldType = TypeName.get(field.asType());

                            if (TypeName.BOOLEAN.equals(fieldType)) return "kSizeBool";
                            if (TypeName.BYTE.equals(fieldType)) return "kSizeInt8";
                            if (TypeName.CHAR.equals(fieldType)) return "kSizeInt8";
                            if (TypeName.DOUBLE.equals(fieldType)) return "kSizeDouble";
                            if (TypeName.FLOAT.equals(fieldType)) return "kSizeFloat";
                            if (TypeName.INT.equals(fieldType)) return "kSizeInt32";
                            if (TypeName.LONG.equals(fieldType)) return "kSizeInt64";
                            if (TypeName.SHORT.equals(fieldType)) return "kSizeInt16";

                            return field.asType() + ".struct.getSize()";
                        })
                        .toList()))
            .build();
    }

    private MethodSpec spec_getSchema(List<RecordComponentElement> fields) {
        return MethodSpec.methodBuilder("getSchema")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .returns(String.class)
            .addCode(
                "return \"$L\";\n",
                String.join(
                    ";",
                    fields.stream()
                        .map(field -> guessSimpleTypeName(TypeName.get(field.asType())) + " " + field.getSimpleName())
                        .toList()))
            .build();
    }

    private MethodSpec spec_getNested(List<RecordComponentElement> fields) {
        return MethodSpec.methodBuilder("getNested")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .returns(
                ArrayTypeName.of(
                    ParameterizedTypeName.get(
                        ClassName.get(Struct.class),
                        WildcardTypeName.subtypeOf(Object.class))))
            .addCode(
                "return new Struct<?>[] { $L };\n",
                String.join(
                    ", ",
                    fields.stream()
                        .filter(field -> !TypeName.get(field.asType()).isPrimitive())
                        .map(field -> field.asType() + ".struct")
                        .toList()))
            .build();
    }

    private MethodSpec spec_unpack(TypeName annotatedClass, List<RecordComponentElement> fields) {
        return MethodSpec.methodBuilder("unpack")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .addParameter(ByteBuffer.class, "bb")
            .returns(annotatedClass)
            .addCode(
                "return new $L($L);\n",
                annotatedClass,
                String.join(
                    ", ",
                    fields.stream()
                        .map(field -> {
                            TypeName fieldType = TypeName.get(field.asType());

                            if (TypeName.BOOLEAN.equals(fieldType)) return "bb.get() == 1";
                            if (TypeName.BYTE.equals(fieldType)) return "bb.get()";
                            if (TypeName.CHAR.equals(fieldType)) return "(char) (bb.get() & 0xFF)";
                            if (TypeName.DOUBLE.equals(fieldType)) return "bb.getDouble()";
                            if (TypeName.FLOAT.equals(fieldType)) return "bb.getFloat()";
                            if (TypeName.INT.equals(fieldType)) return "bb.getInt()";
                            if (TypeName.LONG.equals(fieldType)) return "bb.getLong()";
                            if (TypeName.SHORT.equals(fieldType)) return "bb.getShort()";

                            return field.asType() + ".struct.unpack(bb)";
                        })
                        .toList()))
            .build();
    }

    private MethodSpec spec_pack(TypeName annotatedClass, List<RecordComponentElement> fields) {
        return MethodSpec.methodBuilder("pack")
            .addAnnotation(Override.class)
            .addModifiers(Modifier.PUBLIC)
            .addParameter(ByteBuffer.class, "bb")
            .addParameter(annotatedClass, "value")
            .addCode(
                String.join(
                    "\n",
                    fields.stream()
                        .map(
                            field -> String.format(
                                getFormatStringForFieldPack(TypeName.get(field.asType())),
                                field.getAccessor())
                                + ";")
                        .toList()))
            .build();
    }

    /**
     * See https://github.com/wpilibsuite/allwpilib/blob/main/wpiutil/doc/struct.adoc#standard-declaration for primitive type schema
     */
    private static String guessSimpleTypeName(TypeName type) {
        if (TypeName.BOOLEAN.equals(type)) return "bool";
        if (TypeName.BYTE.equals(type)) return "int8";
        if (TypeName.CHAR.equals(type)) return "char";
        if (TypeName.DOUBLE.equals(type)) return "double";
        if (TypeName.FLOAT.equals(type)) return "float";
        if (TypeName.INT.equals(type)) return "int32";
        if (TypeName.LONG.equals(type)) return "int64";
        if (TypeName.SHORT.equals(type)) return "int16";

        return type.toString().substring(type.toString().lastIndexOf('.') + 1);
    }

    private static String getFormatStringForFieldPack(TypeName fieldType) {
        if (TypeName.BOOLEAN.equals(fieldType)) return "bb.put(value.%s ? (byte) 1 : 0)";
        if (TypeName.BYTE.equals(fieldType)) return "bb.put(value.%s)";
        if (TypeName.CHAR.equals(fieldType)) return "bb.put((byte) value.%s)";
        if (TypeName.DOUBLE.equals(fieldType)) return "bb.putDouble(value.%s)";
        if (TypeName.FLOAT.equals(fieldType)) return "bb.putFloat(value.%s)";
        if (TypeName.INT.equals(fieldType)) return "bb.putInt(value.%s)";
        if (TypeName.LONG.equals(fieldType)) return "bb.putLong(value.%s)";
        if (TypeName.SHORT.equals(fieldType)) return "bb.putShort(value.%s)";

        return fieldType + ".struct.pack(bb, value.%s)";
    }
}
