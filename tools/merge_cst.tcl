# merge_cst.tcl - merge several .cst files into ONE file (gw_sh seems to keep only the last add_file -type cst;
# TangCPC has a single .cst). Usage:  merge_cst <output.cst> {<in1.cst> <in2.cst> ...}
proc merge_cst {out files} {
    file mkdir [file dirname $out]
    set fo [open $out w]
    foreach f $files {
        set fi [open $f r]
        puts $fo "// ---- merged from: $f ----"
        puts $fo [read $fi]
        close $fi
    }
    close $fo
    puts "merge_cst: $out <- $files"
}
