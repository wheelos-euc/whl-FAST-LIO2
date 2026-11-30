"""Export source-owned schemas for the installed-runtime replay test."""

load("@com_google_protobuf//bazel/common:proto_info.bzl", "ProtoInfo")

def _schema_impl(ctx):
    descriptors = depset(transitive = [
        dep[ProtoInfo].transitive_descriptor_sets
        for dep in ctx.attr.deps
    ])
    output = ctx.actions.declare_file(ctx.label.name + ".pb")
    ctx.actions.run_shell(
        inputs = descriptors,
        outputs = [output],
        arguments = [output.path] + [file.path for file in descriptors.to_list()],
        # FileDescriptorSet contains one repeated field; concatenation is valid.
        command = 'output="$1"; shift; cat "$@" > "$output"',
    )
    return [DefaultInfo(files = depset([output]))]

replay_schema = rule(
    implementation = _schema_impl,
    attrs = {"deps": attr.label_list(providers = [ProtoInfo])},
)
