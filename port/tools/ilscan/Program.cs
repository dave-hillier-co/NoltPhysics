using System; using System.Linq; using System.Reflection; using System.Runtime.CompilerServices;
var asm = Assembly.LoadFrom(args[0]);
Type[] types; try { types = asm.GetTypes(); } catch (ReflectionTypeLoadException e) { types = e.Types.Where(t => t != null).ToArray(); }
const BindingFlags F = BindingFlags.Public|BindingFlags.NonPublic|BindingFlags.Instance|BindingFlags.Static|BindingFlags.DeclaredOnly;
var rows = new System.Collections.Generic.List<(int locals,int il,string name,bool aggr)>();
foreach (var t in types) foreach (var m in t.GetMethods(F).Cast<MethodBase>().Concat(t.GetConstructors(F))) {
  MethodBody b; try { b = m.GetMethodBody(); } catch { continue; } if (b == null) continue;
  bool aggr = (m.MethodImplementationFlags & MethodImplAttributes.AggressiveInlining) != 0;
  rows.Add((b.LocalVariables.Count, b.GetILAsByteArray()?.Length ?? 0, t.FullName + "." + m.Name, aggr));
}
Console.WriteLine("AggressiveInlining with > 32 locals (never inlined):");
foreach (var r in rows.Where(r => r.aggr && r.locals > 32).OrderByDescending(r => r.locals)) Console.WriteLine($"  {r.locals,4} locals {r.il,6} IL  {r.name}");
Console.WriteLine($"\nall methods with > 32 locals: {rows.Count(r => r.locals > 32)}");
System.IO.File.WriteAllLines(args[1], rows.Where(r => r.locals > 32).Select(r => $"{r.locals}\t{r.il}\t{(r.aggr?"A":"-")}\t{r.name}"));
